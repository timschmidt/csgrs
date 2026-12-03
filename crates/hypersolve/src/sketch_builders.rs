//! Typed sketch constraint builders grouped by geometric relation family.
//!
//! These builders are a semantic layer over [`SketchSolveProblem`]. They record
//! whether a relation is incidence, distance, or orientation before lowering to
//! generic residuals, so exact replay can later choose the correct proof
//! package. This follows the exact-geometric-computation model:
//! the builder creates proof obligations, but certification remains the trust
//! boundary. The family split mirrors geometric-constraint-solver practice as
//! used by geometric constraint solvers, while the
//! public entity names are SolveSpaceLib-compatible reference vocabulary.

use hyperreal::Real;

use crate::sketch::{
    SketchArcEndpoint, SketchArcLengthSweep, SketchArcPointSweep, SketchArcTangencyBranch,
    SketchCircleTangencyBranch, SketchConstraintHandle, SketchConstraintKind, SketchEntityHandle,
    SketchLineEndpoint, SketchParameterHandle, SketchResidualStrategy, SketchSolveProblem,
    SketchTangentOrientation,
};

/// High-level constraint family retained before residual lowering.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SketchConstraintFamily {
    /// Incidence or positional relation, such as coincident points.
    Incidence,
    /// Dimensional distance relation.
    Distance,
    /// Orientation relation, such as horizontal or vertical.
    Orientation,
    /// Angle relation, such as equal unsigned angle between line pairs.
    Angle,
    /// Tangency relation, such as same-direction G1 tangent carriers.
    Tangency,
    /// Symmetry relation, such as a point constrained to a midpoint.
    Symmetry,
    /// Inequality/domain range relation.
    Range,
    /// Soft objective relation.
    Objective,
}

/// Report emitted when a typed sketch constraint builder records a relation.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstraintBuildReport {
    /// Handle assigned to the retained high-level constraint.
    pub handle: SketchConstraintHandle,
    /// Semantic family used for diagnostics and later proof selection.
    pub family: SketchConstraintFamily,
    /// Expected residual strategy after lowering.
    pub strategy: SketchResidualStrategy,
    /// Retained high-level constraint payload.
    pub kind: SketchConstraintKind,
}

/// Angle relation builders.
pub mod angle {
    use super::*;

    /// Require equal unsigned angles in [0, π] between two ordered pairs of planar line directions.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::EqualAngleLines2`].
    pub fn equal_angle_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualAngleLines2 { a, b, c, d };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Angle,
            strategy: SketchResidualStrategy::SquaredCosineAngleEquality,
            kind,
        }
    }

    /// Require the same oriented turn modulo 2π between two ordered pairs of planar lines.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::EqualOrientedAngleLines2`].
    pub fn equal_oriented_angle_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualOrientedAngleLines2 { a, b, c, d };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Angle,
            strategy: SketchResidualStrategy::OrientedAngleEquality,
            kind,
        }
    }

    /// Require equal oriented turns after projecting four spatial lines into one workplane.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::ProjectedEqualOrientedAngleLines3`].
    pub fn projected_equal_oriented_angle_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualOrientedAngleLines3 {
            workplane,
            a,
            b,
            c,
            d,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Angle,
            strategy: SketchResidualStrategy::ProjectedOrientedAngleEquality,
            kind,
        }
    }
}

/// Tangency relation builders.
pub mod tangency {
    use super::*;

    /// Compare two oriented tangent carriers by zero cross product and strictly positive dot
    /// product. Endpoint coincidence requires a separate constraint.
    pub fn tangent_same_direction_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        candidate: SketchEntityHandle,
        target: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::TangentSameDirectionLines2 { candidate, target };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::TangentSameDirection,
            kind,
        }
    }

    /// Constrain the selected endpoints to coincide on the circle of the given positive radius.
    /// The direction from the selected line endpoint toward its opposite endpoint must be perpendicular
    /// to the radial vector and strictly on the requested clockwise or counterclockwise branch.
    pub fn arc_line_tangent2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ArcLineTangent2 {
            arc,
            arc_endpoint,
            line,
            line_endpoint,
            orientation,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ArcLineTangent,
            kind,
        }
    }

    /// Require both positive-radius arcs to share their selected endpoint and have collinear radial
    /// vectors there. The branch selects a strictly positive or strictly negative radial dot product.
    pub fn arc_arc_tangent2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_endpoint: SketchArcEndpoint,
        second: SketchEntityHandle,
        second_endpoint: SketchArcEndpoint,
        branch: SketchArcTangencyBranch,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ArcArcTangent2 {
            first,
            first_endpoint,
            second,
            second_endpoint,
            branch,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ArcArcTangent,
            kind,
        }
    }

    /// At the supplied parameter require the cubic point to coincide with the selected arc endpoint
    /// on a circle of positive radius. The derivative must be perpendicular to the radial vector
    /// with the strictly signed cross product chosen by the orientation.
    pub fn arc_cubic_tangent2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ArcCubicTangent2 {
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ArcCubicTangent,
            kind,
        }
    }

    /// Require oriented arc-cubic tangency at the supplied parameter and a zero second derivative
    /// of squared circle incidence. The positive radius and nonzero cubic velocity make this a
    /// regular contact test.
    pub fn arc_cubic_second_order_contact2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ArcCubicSecondOrderContact2 {
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ArcCubicSecondOrderContact,
            kind,
        }
    }

    /// Project the selected spatial endpoint and its direction toward the opposite endpoint into
    /// a unit workplane. Apply the planar arc-line contact tests in that frame. A segment normal
    /// to the workplane has no projected tangent.
    #[allow(clippy::too_many_arguments)]
    pub fn projected_arc_line_tangent3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedArcLineTangent3 {
            workplane,
            arc,
            arc_endpoint,
            line,
            line_endpoint,
            orientation,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedArcLineTangent,
            kind,
        }
    }

    /// Require the projected supporting line to touch the planar circle in a unit workplane.
    /// Replay checks the denominator-cleared distance equation and strict positivity of both
    /// the projected squared direction length and the unsquared circle radius.
    pub fn projected_line_circle_tangent3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedLineCircleTangent3 {
            workplane,
            line,
            circle,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedLineCircleTangency,
            kind,
        }
    }

    /// Require one contact between two planar circles with positive radii. The selected branch
    /// equates their squared center distance to the squared sum or difference of radii.
    /// The internal branch also requires distinct centers.
    pub fn circle_circle_tangent2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        first: SketchEntityHandle,
        second: SketchEntityHandle,
        branch: SketchCircleTangencyBranch,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::CircleCircleTangent2 {
            first,
            second,
            branch,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::CircleCircleTangency,
            kind,
        }
    }

    /// In a unit workplane, compare the projected cubic point and derivative at the supplied parameter
    /// with the selected planar arc endpoint. Require a positive radius and a strictly oriented
    /// perpendicular derivative. A derivative normal to the plane fails.
    #[allow(clippy::too_many_arguments)]
    pub fn projected_arc_cubic_curve_tangent3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedArcCubicCurveTangent3 {
            workplane,
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedArcCubicCurveTangent,
            kind,
        }
    }

    /// Require regular oriented contact between the projected cubic and the selected positive-radius
    /// arc. Test squared speed plus radial acceleration in workplane coordinates for equality to zero.
    #[allow(clippy::too_many_arguments)]
    pub fn projected_arc_cubic_curve_second_order_contact3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        arc: SketchEntityHandle,
        arc_endpoint: SketchArcEndpoint,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        orientation: SketchTangentOrientation,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedArcCubicCurveSecondOrderContact3 {
            workplane,
            arc,
            arc_endpoint,
            cubic,
            parameter,
            orientation,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedArcCubicCurveSecondOrderContact,
            kind,
        }
    }

    /// Constrain the selected line endpoint to the cubic point at the retained parameter.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::CubicLineTangent2`].
    pub fn cubic_line_tangent2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::CubicLineTangent2 {
            cubic,
            parameter,
            line,
            line_endpoint,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::CubicLineTangent,
            kind,
        }
    }

    /// Constrain a projected line endpoint and outgoing direction against a planar cubic.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::ProjectedCubicLineTangent3`].
    pub fn projected_cubic_line_tangent3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedCubicLineTangent3 {
            workplane,
            cubic,
            parameter,
            line,
            line_endpoint,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedCubicLineTangent,
            kind,
        }
    }

    /// Constrain a spatial cubic and a selected line endpoint in workplane coordinates.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::ProjectedCubicCurveLineTangent3`].
    pub fn projected_cubic_curve_line_tangent3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
        line: SketchEntityHandle,
        line_endpoint: SketchLineEndpoint,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedCubicCurveLineTangent3 {
            workplane,
            cubic,
            parameter,
            line,
            line_endpoint,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedCubicCurveLineTangent,
            kind,
        }
    }

    /// Require oriented G1 contact between two projected spatial cubics.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::ProjectedCubicCurveCubicCurveTangent3`].
    pub fn projected_cubic_curve_cubic_curve_tangent3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedCubicCurveCubicCurveTangent3 {
            workplane,
            first,
            first_parameter,
            second,
            second_parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedCubicCurveCubicCurveTangent,
            kind,
        }
    }

    /// Require parametric C2 contact between two projected spatial cubics.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::ProjectedCubicCurveCubicCurveC2Continuity3`].
    pub fn projected_cubic_curve_cubic_curve_c2_continuity3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedCubicCurveCubicCurveC2Continuity3 {
            workplane,
            first,
            first_parameter,
            second,
            second_parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedCubicCurveCubicCurveC2Continuity,
            kind,
        }
    }

    /// Require regular oriented G2 contact between two projected spatial cubics.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::ProjectedCubicCurveCubicCurveG2Continuity3`].
    pub fn projected_cubic_curve_cubic_curve_g2_continuity3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedCubicCurveCubicCurveG2Continuity3 {
            workplane,
            first,
            first_parameter,
            second,
            second_parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::ProjectedCubicCurveCubicCurveG2Continuity,
            kind,
        }
    }

    /// Require oriented G1 contact at the retained parameters of two planar cubics.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::CubicCubicTangent2`].
    pub fn cubic_cubic_tangent2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::CubicCubicTangent2 {
            first,
            first_parameter,
            second,
            second_parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::CubicCubicTangent,
            kind,
        }
    }

    /// Require oriented G1 contact and equal signed curvature between two planar cubics.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::CubicCubicG2Continuity2`].
    pub fn cubic_cubic_g2_continuity2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::CubicCubicG2Continuity2 {
            first,
            first_parameter,
            second,
            second_parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::CubicCubicG2Continuity,
            kind,
        }
    }

    /// Require equal parameterized jets at the retained parameters of two planar cubics.
    ///
    /// Returns the retained constraint handle and strategy metadata for
    /// [`SketchConstraintKind::CubicCubicC2Continuity2`].
    pub fn cubic_cubic_c2_continuity2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        first: SketchEntityHandle,
        first_parameter: SketchParameterHandle,
        second: SketchEntityHandle,
        second_parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::CubicCubicC2Continuity2 {
            first,
            first_parameter,
            second,
            second_parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Tangency,
            strategy: SketchResidualStrategy::CubicCubicC2Continuity,
            kind,
        }
    }
}

/// Incidence and positional relation builders.
pub mod incidence {
    use super::*;

    /// Retain [`SketchSolveProblem::add_points_coincident`] as an active incidence relation. The
    /// report identifies the source handle, operands and
    /// [`SketchResidualStrategy::CoordinateEquality`] strategy.
    pub fn points_coincident(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointsCoincident { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::CoordinateEquality,
            kind,
        }
    }

    /// Require the distance between a planar point and circle center to equal the retained radius.
    ///
    /// [`SketchConstraintKind::PointOnCircle`] replays the squared-distance equation and
    /// checks the unsquared radius sign. At radius zero, only the center satisfies both rows.
    pub fn point_on_circle(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointOnCircle { point, circle };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::SquaredIncidence,
            kind,
        }
    }

    /// Require membership on a positive-radius planar arc with the closed sector selected by [`SketchArcPointSweep`].
    pub fn point_on_arc2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointOnArc2 { point, arc, sweep };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::PointArcIncidence,
            kind,
        }
    }

    /// Require a spatial point’s workplane projection to lie on a planar circle.
    ///
    /// [`SketchConstraintKind::ProjectedPointOnCircle3`] checks the workplane’s unit quaternion,
    /// projects relative to its origin and checks planar distance and the unsquared radius sign.
    /// Displacement normal to the plane leaves membership unchanged.
    pub fn projected_point_on_circle3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        circle: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointOnCircle3 {
            workplane,
            point,
            circle,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::ProjectedSquaredIncidence,
            kind,
        }
    }

    /// Project through the unit workplane frame and check the same radius and sector as [`point_on_arc2`].
    pub fn projected_point_on_arc3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcPointSweep,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointOnArc3 {
            workplane,
            point,
            arc,
            sweep,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::ProjectedPointArcIncidence,
            kind,
        }
    }

    /// Add a 2D point-on-line incidence relation.
    ///
    /// Lowering emits the unnormalized exact row
    /// `cross(point - line_start, line_end - line_start) == 0`. Segment
    /// containment and nondegenerate-line policy remain explicit domain or
    /// range obligations. This does so by keeping collinearity as exact replay evidence
    /// rather than a rounded projection tolerance, and follows the geometric-constraint literature
    /// by retaining the point/line incidence relation semantically.
    pub fn point_on_line2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointOnLine2 { point, line };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::PointLineIncidence,
            kind,
        }
    }

    /// Add a projected 3D point-on-line incidence relation.
    ///
    /// The 3D point and 3D line direction are projected through a retained
    /// workplane and replayed by exact `U/V` collinearity. The workplane unit
    /// guard is part of the proof package, following the exact-geometric-computation model; the retained frame uses the unit-quaternion construction's
    /// unit-quaternion rotation matrix.
    pub fn projected_point_on_line3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointOnLine3 {
            workplane,
            point,
            line,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::ProjectedPointLineIncidence,
            kind,
        }
    }

    /// Retain a [cubic incidence constraint](SketchConstraintKind::PointOnCubic2)
    /// and return its handle, source operands and lowering strategy.
    pub fn point_on_cubic2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointOnCubic2 {
            point,
            cubic,
            parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::CubicBezierIncidence,
            kind,
        }
    }

    /// Retain a [cubic incidence constraint](SketchConstraintKind::ProjectedPointOnCubic3)
    /// and return its handle, source operands and lowering strategy.
    pub fn projected_point_on_cubic3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointOnCubic3 {
            workplane,
            point,
            cubic,
            parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::ProjectedCubicBezierIncidence,
            kind,
        }
    }

    /// Retain a [cubic incidence constraint](SketchConstraintKind::ProjectedPointOnCubicCurve3)
    /// and return its handle, source operands and lowering strategy.
    pub fn projected_point_on_cubic_curve3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        cubic: SketchEntityHandle,
        parameter: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointOnCubicCurve3 {
            workplane,
            point,
            cubic,
            parameter,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Incidence,
            strategy: SketchResidualStrategy::ProjectedCubicCurveIncidence,
            kind,
        }
    }
}

/// Dimensional relation builders.
pub mod distance {
    use super::*;

    /// Retain [`SketchSolveProblem::add_point_point_distance`] as an active distance relation. The
    /// report identifies the source handle, operands and [`SketchResidualStrategy::SquaredDistance`]
    /// strategy.
    pub fn point_point_distance(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointPointDistance { a, b, distance };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredDistance,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_point_point_distance_range`] as an active distance relation.
    /// The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::BoundedSquaredDistance`] strategy.
    pub fn point_point_distance_range(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointPointDistanceRange { a, b, lower, upper };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::BoundedSquaredDistance,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_point_point_distance_range`] as an active distance
    /// relation. The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::BoundedSquaredProjectedDistance`] strategy.
    pub fn projected_point_point_distance_range(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointPointDistanceRange {
            workplane,
            a,
            b,
            lower,
            upper,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::BoundedSquaredProjectedDistance,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_point_point_distance`] as an active distance
    /// relation. The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::SquaredProjectedDistance`] strategy.
    pub fn projected_point_point_distance(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointPointDistance {
            workplane,
            a,
            b,
            distance,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedDistance,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_point_radius_equality3`] as an active distance
    /// relation. The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::SquaredProjectedPointRadiusEquality`] strategy.
    pub fn projected_point_radius_equality3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointRadiusEquality3 {
            workplane,
            a,
            b,
            curve,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedPointRadiusEquality,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::ProjectedPointLineRadiusEquality3`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn projected_point_line_radius_equality3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointLineRadiusEquality3 {
            workplane,
            point,
            line,
            curve,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedPointLineRadiusEquality,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_equal_point_point_distances3`] as an active distance
    /// relation. The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::SquaredProjectedEqualPointPointDistances`] strategy.
    pub fn projected_equal_point_point_distances3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        c: SketchEntityHandle,
        d: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualPointPointDistances3 {
            workplane,
            a,
            b,
            c,
            d,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedEqualPointPointDistances,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::ProjectedPointLineDistance`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn projected_point_line_distance(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointLineDistance {
            workplane,
            point,
            line,
            distance,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedPointLineDistance,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::ProjectedPointLineDistanceRange`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn projected_point_line_distance_range(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointLineDistanceRange {
            workplane,
            point,
            line,
            lower,
            upper,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::BoundedSquaredProjectedPointLineDistance,
            kind,
        }
    }

    /// Add a 2D line equal-length relation.
    ///
    /// Lowering compares squared segment lengths exactly. This is the
    /// polynomial proof form preferred by the exact-geometric-computation model; true-length proposal forms can be retained
    /// separately when a caller needs SolveSpace-style UI behavior.
    pub fn equal_length_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualLengthLines2 { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredLineLengthEquality,
            kind,
        }
    }

    /// Add [`SketchConstraintKind::LengthRatioLines2`] and return its handle, distance family and
    /// selected proof strategy. Replay requires a positive denominator length for every
    /// candidate.
    pub fn length_ratio_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        numerator: Real,
        denominator: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::LengthRatioLines2 {
            a,
            b,
            numerator,
            denominator,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredLineLengthRatio,
            kind,
        }
    }

    /// Add [`SketchConstraintKind::LengthDifferenceLines2`] and return its handle, distance
    /// family and selected proof strategy. Replay requires a nonnegative distance parameter for
    /// every candidate.
    pub fn length_difference_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        longer: SketchEntityHandle,
        shorter: SketchEntityHandle,
        difference: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::LengthDifferenceLines2 {
            longer,
            shorter,
            difference,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredLineLengthDifference,
            kind,
        }
    }

    /// Compare the planar segment with the minor arc on a positive-radius circle.
    /// Replay checks both endpoints, squared length using the principal inverse cosine, and the radius sign.
    pub fn equal_line_arc_length2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualLineArcLength2 { line, arc };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::LineArcLength,
            kind,
        }
    }

    /// Compare the segment with the selected sweep on a positive-radius circle.
    /// The signed endpoint determinant selects orientation, and the major branch uses the complement in a full turn.
    pub fn equal_line_arc_sweep_length2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcLengthSweep,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualLineArcSweepLength2 { line, arc, sweep };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::LineArcSweepLength,
            kind,
        }
    }

    /// Compare the spatial displacement projected into a unit workplane with the selected planar arc length.
    /// Replay uses the unit-frame guard and the planar positive-radius sweep obligations.
    pub fn projected_equal_line_arc_sweep_length3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        arc: SketchEntityHandle,
        sweep: SketchArcLengthSweep,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualLineArcSweepLength3 {
            workplane,
            line,
            arc,
            sweep,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::ProjectedLineArcSweepLength,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::PointLineDistance2`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn point_line_distance2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
        distance: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PointLineDistance2 {
            point,
            line,
            distance,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredPointLineDistance,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::EqualLengthPointLineDistance2`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn equal_length_point_line_distance2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        length_line: SketchEntityHandle,
        point: SketchEntityHandle,
        distance_line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualLengthPointLineDistance2 {
            length_line,
            point,
            distance_line,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredLineLengthPointLineDistance,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::EqualPointLineDistances2`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn equal_point_line_distances2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a_point: SketchEntityHandle,
        a_line: SketchEntityHandle,
        b_point: SketchEntityHandle,
        b_line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualPointLineDistances2 {
            a_point,
            a_line,
            b_point,
            b_line,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredEqualPointLineDistances,
            kind,
        }
    }

    /// Add an exact equal-radius relation for 2D circles or circular arcs.
    ///
    /// The relation lowers to direct equality of retained radius carriers.
    /// Radius positivity is deliberately a separate entity-domain obligation,
    /// not an implicit solver tolerance.
    pub fn equal_radius2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::EqualRadius2 { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::RadiusEquality,
            kind,
        }
    }

    /// Add an exact concentricity relation for 2D circles or circular arcs.
    ///
    /// Lowering replays equality between retained center coordinates. It does
    /// not imply equal radii and it does not derive topology from a rounded
    /// center-distance tolerance. This retained-object
    /// boundary applied to the SolveSpace-style concentric constraint
    /// vocabulary remains visible in diagnostics.
    pub fn concentric2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::Concentric2 { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::Concentricity,
            kind,
        }
    }

    /// Add a projected 3D point-to-circle/arc center relation.
    ///
    /// The 3D point is projected through a retained workplane and replayed
    /// against the exact retained center coordinates of a circle or circular
    /// arc. The workplane unit guard is part of the generated proof package,
    /// under the exact-decision discipline, and the U/V frame uses the unit-quaternion construction's quaternion
    /// rotation matrix. The relation is kept distinct from point-on-circle and
    /// radius equality so the SolveSpace-style concentric intent described by
    /// the geometric-constraint vocabulary remains visible in diagnostics.
    pub fn projected_point_concentric3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        point: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointConcentric3 {
            workplane,
            point,
            curve,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::ProjectedConcentricity,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_equal_length_lines3`] as an active distance
    /// relation. The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::SquaredProjectedLineLengthEquality`] strategy.
    pub fn projected_equal_length_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualLengthLines3 { workplane, a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedLineLengthEquality,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_line_radius_equality3`] as an active distance
    /// relation. The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::SquaredProjectedLineRadiusEquality`] strategy.
    pub fn projected_line_radius_equality3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        curve: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedLineRadiusEquality3 {
            workplane,
            line,
            curve,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedLineRadiusEquality,
            kind,
        }
    }

    /// Retain [`SketchSolveProblem::add_projected_line_length_range3`] as an active distance relation.
    /// The report identifies the source handle, operands and
    /// [`SketchResidualStrategy::BoundedSquaredProjectedLineLength`] strategy.
    pub fn projected_line_length_range3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        line: SketchEntityHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedLineLengthRange3 {
            workplane,
            line,
            lower,
            upper,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::BoundedSquaredProjectedLineLength,
            kind,
        }
    }

    /// Add [`SketchConstraintKind::ProjectedLengthRatioLines3`] and return its handle, distance
    /// family and selected proof strategy. Replay requires a positive denominator length for
    /// every candidate.
    pub fn projected_length_ratio_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        numerator: Real,
        denominator: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedLengthRatioLines3 {
            workplane,
            a,
            b,
            numerator,
            denominator,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedLineLengthRatio,
            kind,
        }
    }

    /// Add [`SketchConstraintKind::ProjectedPointDistanceRatio3`] and return its handle, distance
    /// family and selected proof strategy. Replay requires a positive denominator length for
    /// every candidate.
    pub fn projected_point_distance_ratio3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        first: (SketchEntityHandle, SketchEntityHandle),
        second: (SketchEntityHandle, SketchEntityHandle),
        numerator: Real,
        denominator: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointDistanceRatio3 {
            workplane,
            a: first.0,
            b: first.1,
            c: second.0,
            d: second.1,
            numerator,
            denominator,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedPointDistanceRatio,
            kind,
        }
    }

    /// Add [`SketchConstraintKind::ProjectedLengthDifferenceLines3`] and return its handle,
    /// distance family and selected proof strategy. Replay requires a nonnegative distance
    /// parameter for every candidate.
    pub fn projected_length_difference_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        longer: SketchEntityHandle,
        shorter: SketchEntityHandle,
        difference: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedLengthDifferenceLines3 {
            workplane,
            longer,
            shorter,
            difference,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedLineLengthDifference,
            kind,
        }
    }

    /// Add [`SketchConstraintKind::ProjectedPointDistanceDifference3`] and return its handle,
    /// distance family and selected proof strategy. Replay requires a nonnegative distance
    /// parameter for every candidate.
    pub fn projected_point_distance_difference3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        longer: (SketchEntityHandle, SketchEntityHandle),
        shorter: (SketchEntityHandle, SketchEntityHandle),
        difference: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPointDistanceDifference3 {
            workplane,
            longer_a: longer.0,
            longer_b: longer.1,
            shorter_a: shorter.0,
            shorter_b: shorter.1,
            difference,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedPointDistanceDifference,
            kind,
        }
    }

    /// Compare a projected segment length with a distance to an infinite supporting line in
    /// the same workplane. Replay requires a nonzero projected supporting direction.
    pub fn projected_equal_length_point_line_distance3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        length_line: SketchEntityHandle,
        point: SketchEntityHandle,
        distance_line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualLengthPointLineDistance3 {
            workplane,
            length_line,
            point,
            distance_line,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedLineLengthPointLineDistance,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::ProjectedEqualPointDistancePointLineDistance3`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn projected_equal_point_distance_point_line_distance3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        point: SketchEntityHandle,
        line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualPointDistancePointLineDistance3 {
            workplane,
            a,
            b,
            point,
            line,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedPointDistancePointLineDistance,
            kind,
        }
    }

    /// Record [`SketchConstraintKind::ProjectedEqualPointLineDistances3`] as a distance constraint.
    /// The report carries the source handle, operand selection and lowering strategy.
    pub fn projected_equal_point_line_distances3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a_point: SketchEntityHandle,
        a_line: SketchEntityHandle,
        b_point: SketchEntityHandle,
        b_line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedEqualPointLineDistances3 {
            workplane,
            a_point,
            a_line,
            b_point,
            b_line,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Distance,
            strategy: SketchResidualStrategy::SquaredProjectedEqualPointLineDistances,
            kind,
        }
    }
}

/// Orientation relation builders.
pub mod orientation {
    use super::*;

    /// Add a horizontal 2D line relation.
    pub fn horizontal(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::Horizontal { line };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::CoordinateEquality,
            kind,
        }
    }

    /// Add a vertical 2D line relation.
    pub fn vertical(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        line: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::Vertical { line };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::CoordinateEquality,
            kind,
        }
    }

    /// Parallel planar lines have zero direction cross product. Each candidate must also
    /// prove that both segment directions have positive squared length.
    pub fn parallel_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ParallelLines2 { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::DirectionCrossProduct,
            kind,
        }
    }

    /// Perpendicular planar lines have zero direction dot product. Each candidate must also
    /// prove that both segment directions have positive squared length.
    pub fn perpendicular_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::PerpendicularLines2 { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::DirectionDotProduct,
            kind,
        }
    }

    /// Parallelism in the workplane requires a unit frame, zero projected cross product and
    /// positive squared length for each projected direction. A segment normal to the plane fails.
    pub fn projected_parallel_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedParallelLines3 { workplane, a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::ProjectedDirectionCrossProduct,
            kind,
        }
    }

    /// Perpendicularity in the workplane requires a unit frame, zero projected dot product and
    /// positive squared length for each projected direction. A segment normal to the plane fails.
    pub fn projected_perpendicular_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedPerpendicularLines3 { workplane, a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::ProjectedDirectionDotProduct,
            kind,
        }
    }

    /// Require a unit workplane frame, zero projected cross product and strictly positive
    /// projected dot product. A vanished or oppositely oriented projection fails.
    pub fn projected_same_direction_lines3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedSameDirectionLines3 { workplane, a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::ProjectedDirectionSameOrientation,
            kind,
        }
    }

    /// Equally oriented planar lines have zero direction cross product and strictly positive
    /// dot product. Either collapsed segment fails the orientation test.
    pub fn same_direction_lines2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::SameDirectionLines2 { a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Orientation,
            strategy: SketchResidualStrategy::DirectionSameOrientation,
            kind,
        }
    }
}

/// Symmetry and midpoint relation builders.
pub mod symmetry {
    use super::*;

    /// Constrain a planar point to the midpoint of two endpoints.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::AtMidpoint2`].
    pub fn at_midpoint2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        point: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::AtMidpoint2 { point, a, b };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Symmetry,
            strategy: SketchResidualStrategy::MidpointCoordinateEquality,
            kind,
        }
    }

    /// Reflect two planar points across the horizontal line at the supplied exact height.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::SymmetricHorizontal2`].
    pub fn symmetric_horizontal2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis_y: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::SymmetricHorizontal2 { a, b, axis_y };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Symmetry,
            strategy: SketchResidualStrategy::AxisSymmetryCoordinateEquality,
            kind,
        }
    }

    /// Reflect two planar points across the vertical line at the supplied exact x coordinate.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::SymmetricVertical2`].
    pub fn symmetric_vertical2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis_x: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::SymmetricVertical2 { a, b, axis_x };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Symmetry,
            strategy: SketchResidualStrategy::AxisSymmetryCoordinateEquality,
            kind,
        }
    }

    /// Require two planar points to be mirror images across the supporting line of a segment.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::SymmetricLine2`].
    pub fn symmetric_line2(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::SymmetricLine2 { a, b, axis };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Symmetry,
            strategy: SketchResidualStrategy::LineSymmetryPolynomial,
            kind,
        }
    }

    /// Require two spatial points to project to mirror images in a retained workplane.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::ProjectedSymmetricLine3`].
    pub fn projected_symmetric_line3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        workplane: SketchEntityHandle,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        axis: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ProjectedSymmetricLine3 {
            workplane,
            a,
            b,
            axis,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Symmetry,
            strategy: SketchResidualStrategy::ProjectedLineSymmetryPolynomial,
            kind,
        }
    }

    /// Require two spatial points to be mirror images across a retained workplane.
    ///
    /// Returns the retained handle, kind, family and lowering strategy for
    /// [`SketchConstraintKind::SymmetricWorkplane3`].
    pub fn symmetric_workplane3(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        a: SketchEntityHandle,
        b: SketchEntityHandle,
        workplane: SketchEntityHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::SymmetricWorkplane3 { a, b, workplane };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Symmetry,
            strategy: SketchResidualStrategy::WorkplaneSymmetryPolynomial,
            kind,
        }
    }
}

/// Inequality and parameter-domain builders.
pub mod ranges {
    use super::*;

    /// Retain the [scalar relation](SketchConstraintKind::ParameterRange) and return its handle,
    /// source operands and lowering strategy.
    pub fn parameter_range(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        parameter: SketchParameterHandle,
        lower: Option<Real>,
        upper: Option<Real>,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ParameterRange {
            parameter,
            lower,
            upper,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Range,
            strategy: SketchResidualStrategy::ParameterRange,
            kind,
        }
    }

    /// Retain the [scalar relation](SketchConstraintKind::ParameterOrdering) and return its handle,
    /// source operands and lowering strategy.
    pub fn parameter_ordering(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        lower: SketchParameterHandle,
        upper: SketchParameterHandle,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ParameterOrdering { lower, upper };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Range,
            strategy: SketchResidualStrategy::ParameterOrdering,
            kind,
        }
    }

    /// Retain the [scalar relation](SketchConstraintKind::ParameterMargin) and return its handle,
    /// source operands and lowering strategy.
    pub fn parameter_margin(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        lower: SketchParameterHandle,
        upper: SketchParameterHandle,
        margin: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::ParameterMargin {
            lower,
            upper,
            margin,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Range,
            strategy: SketchResidualStrategy::ParameterMargin,
            kind,
        }
    }
}

/// Soft objective builders.
pub mod objective {
    use super::*;

    /// Retain the [scalar relation](SketchConstraintKind::StayNearParameter) and return its handle,
    /// source operands and lowering strategy.
    pub fn stay_near_parameter(
        sketch: &mut SketchSolveProblem,
        name: impl Into<String>,
        parameter: SketchParameterHandle,
        target: Real,
        weight: Real,
    ) -> SketchConstraintBuildReport {
        let kind = SketchConstraintKind::StayNearParameter {
            parameter,
            target,
            weight,
        };
        let handle = sketch.add_constraint(name, kind.clone(), false, true);
        SketchConstraintBuildReport {
            handle,
            family: SketchConstraintFamily::Objective,
            strategy: SketchResidualStrategy::SoftObjective,
            kind,
        }
    }
}
