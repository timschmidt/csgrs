//! Typed sketch constraint builders grouped by geometric relation family.
//!
//! Each builder appends one constraint and requires an available 32-bit constraint handle.
//! [`SketchSolveProblem::check_capacity`] checks a batch size before construction.
//!
//! Builders store the supplied handles and values as active, driving constraints.
//! Each returns the new handle together with its source payload, family and expected
//! lowering strategy. Lowering resolves the handles and generates residual rows.
//! [Form extraction](SketchSolveProblem::residual_forms_for_constraint) uses
//! the handle to retrieve the equations, inequality guards and any proposal
//! expressions for that relation. A builder report certifies neither the input
//! types nor the candidate. Inspect lowering diagnostics and replay the rows at
//! the proposed parameter values.
//!
//! Every cubic parameter evaluates the polynomial, including outside the authored
//! span. Add a [range](SketchSolveProblem::add_parameter_range) from zero to one
//! per parameter when incidence or contact must lie on that span. Projected
//! relations compare U/V coordinates in a unit frame. They allow different
//! heights unless a separate constraint fixes them.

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
    /// Relation category for grouping source constraints in a caller’s diagnostics.
    pub family: SketchConstraintFamily,
    /// Principal construction for the requested relation. Auxiliary rows
    /// can use other strategies, such as the workplane unit check.
    pub strategy: SketchResidualStrategy,
    /// Retained high-level constraint payload.
    pub kind: SketchConstraintKind,
}

/// Compare pairs of line angles, retaining orientation for signed and projected relations.
pub mod angle {
    use super::*;

    /// Compare unsigned angles in [0, π] for two ordered pairs of nonzero planar directions.
    /// The dot-product sign check excludes unequal supplementary angles that share
    /// a squared cosine. Right angles and mirror images agree. See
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

    /// Require equal turns modulo 2π. Replay forms a (dot, cross) vector for each ordered pair of
    /// planar directions. Parallel vectors with positive dot product select the same turn and
    /// exclude collapsed directions.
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

    /// Compare oriented turns modulo 2π in the U/V plane of a unit workplane. A spatial segment
    /// normal to the plane contributes a zero direction and fails the orientation check.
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

/// Select contact branches and record tangent or second-order conditions on the source entities.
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
    /// Use [`SketchSolveProblem::add_parameter_range`] with bounds 0 and 1 for contact on the authored span.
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
    /// arc. For projected position B and planar circle center C, the additional equation is
    /// `B′·B′ + (B − C)·B″ = 0` at the retained parameter.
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

    /// Require the selected endpoint to coincide with the planar cubic point. The line direction
    /// from this endpoint toward the other must be parallel to the derivative with strictly
    /// positive dot product. A stationary derivative fails.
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

    /// Match a projected spatial line endpoint to a planar cubic point. The outgoing projected
    /// direction and the planar velocity must be parallel with positive dot product. A line normal
    /// to the plane fails.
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

    /// Project both the spatial cubic and the spatial line. In U/V, require endpoint incidence and
    /// a nonzero derivative pointing along the line from the selected endpoint toward the other.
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

    /// Require the two projected positions to agree and their velocities to be parallel with
    /// positive dot product. Speeds may differ. Either stationary projection fails.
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

    /// Equate the two projected positions, velocities and accelerations at the retained
    /// parameters. Matching stationary derivatives are allowed.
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

    /// Require the projected cubics to meet with codirected nonzero velocities and the same signed
    /// curvature. The curvature sign check admits two zero curvatures.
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

    /// Require planar incidence and codirected nonzero velocities. The two velocities may differ
    /// in magnitude and each derivative uses its own parameter.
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

    /// Require planar incidence, codirected nonzero velocities and equal signed curvature. The
    /// magnitude and sign rows admit a common zero curvature and exclude opposite nonzero
    /// curvatures.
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

    /// Equate planar positions and both derivatives through order two at the retained parameters.
    /// Matching stationary jets qualify even when no oriented tangent exists.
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

/// Place points on retained geometry or require coincidence, including workplane projections.
pub mod incidence {
    use super::*;

    /// Require equal coordinates for two points of the same dimension. Lowering emits one equality
    /// per coordinate. See [`SketchSolveProblem::add_points_coincident`] and
    /// [`SketchResidualStrategy::CoordinateEquality`].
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

    /// Require zero planar determinant with a strictly positive squared line direction. The point
    /// can lie beyond either endpoint of the defining segment.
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

    /// Retain [supporting-line incidence in a workplane](SketchConstraintKind::ProjectedPointOnLine3).
    /// The unit frame and nonzero projected direction are checked during replay.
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

    /// Equate the point with the two Bernstein coordinates of the planar cubic. Use a [parameter
    /// range](SketchSolveProblem::add_parameter_range) to exclude polynomial extensions.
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

    /// Match the projected spatial point with the planar cubic at the retained parameter. The
    /// normal coordinate remains free. Bound the parameter separately for a finite span.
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

    /// Project the spatial point and the spatial cubic controls into the same unit workplane. Both
    /// U/V coordinates must agree at the retained parameter. The parameter can lie outside [0, 1].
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

/// Constrain lengths, radii, ratios and arc sweeps using the referenced sketch entities.
pub mod distance {
    use super::*;

    /// Compare the squared separation of two points with the squared distance scalar. Either
    /// scalar sign yields the same equality. A sign requirement needs its own constraint. See
    /// [`SketchSolveProblem::add_point_point_distance`] and
    /// [`SketchResidualStrategy::SquaredDistance`].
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

    /// Bound the separation of two points of equal dimension. Lowering checks nonnegative, ordered
    /// bounds before emitting the inclusive squared-distance rows. Omitting both bounds leaves a
    /// reference-only row. See [`SketchSolveProblem::add_point_point_distance_range`] and
    /// [`SketchResidualStrategy::BoundedSquaredDistance`].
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

    /// Bound the distance between two spatial points after projection into the workplane. Finite
    /// bounds generate a unit-frame guard and inclusive squared comparisons. With no bounds the
    /// resolved relation has no equation. See
    /// [`SketchSolveProblem::add_projected_point_point_distance_range`] and
    /// [`SketchResidualStrategy::BoundedSquaredProjectedDistance`].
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

    /// Compare squared point separation in workplane coordinates with the squared distance scalar.
    /// The unit-frame row accompanies the metric row. Separation along the frame normal is
    /// unrestricted. See [`SketchSolveProblem::add_projected_point_point_distance`] and
    /// [`SketchResidualStrategy::SquaredProjectedDistance`].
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

    /// Compare the squared projected point separation with the squared radius of a planar circle
    /// or arc. The metric row ignores the sign of the radius and the selection of arc endpoints.
    /// See [`SketchSolveProblem::add_projected_point_radius_equality3`] and
    /// [`SketchResidualStrategy::SquaredProjectedPointRadiusEquality`].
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

    /// Match the distance to the projected infinite support with the magnitude of a planar circle
    /// or arc radius. The projected line must have positive squared length. Radius sign and arc
    /// endpoint selection do not enter the squared equality.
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

    /// Compare two squared point-pair distances in the same workplane. A unit-quaternion row
    /// guards the two projected measurements. See
    /// [`SketchSolveProblem::add_projected_equal_point_point_distances3`] and
    /// [`SketchResidualStrategy::SquaredProjectedEqualPointPointDistances`].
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

    /// Constrain unsigned distance in U/V to the projected infinite line. Replay requires nonzero
    /// projected direction and a nonnegative target. Signed distances are proposal forms.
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

    /// Bound unsigned distance to the projected infinite support. Each supplied endpoint is
    /// inclusive and requires positive projected direction length. With no bounds, references are
    /// validated and no metric or direction row is emitted.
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

    /// Require equal squared lengths of two planar segments using their endpoint displacements.
    /// Construction preflight checks segment degeneracy separately. See
    /// [`SketchSolveProblem::add_equal_length_lines2`] and
    /// [`SketchResidualStrategy::SquaredLineLengthEquality`].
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

    /// Set the ratio of the two planar segment lengths to `numerator / denominator`. Lowering
    /// needs structural evidence of a nonnegative numerator and positive denominator. Each
    /// candidate must also have positive second length.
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

    /// Require the planar lengths to differ by the retained distance, longer minus shorter. Replay
    /// checks the unsquared distance for nonnegativity and selects the longer branch separately
    /// from the squared equality. A zero difference permits equal lengths.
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

    /// Match unsigned distance to the infinite line. Replay checks the squared determinant
    /// equation, nonzero supporting direction and nonnegative target. Either side is allowed,
    /// including incidence at distance zero.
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

    /// Match a planar segment length to unsigned distance from the point to the infinite support
    /// of `distance_line`. That support requires a nonzero direction. The compared segment can
    /// collapse when the point lies on the support.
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

    /// Compare unsigned distances to two infinite supporting lines by cross multiplying squared
    /// determinants and lengths. Both directions must remain nonzero at replay.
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

    /// Equate the signed radius parameters of two planar circles or arcs. Lowering subtracts the
    /// parameters. Positivity and incidence require separate obligations. See
    /// [`SketchSolveProblem::add_equal_radius2`] and [`SketchResidualStrategy::RadiusEquality`].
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

    /// Equate both center coordinates of two planar circles or arcs. Their radii and endpoint
    /// selections are independent of these two rows. See [`SketchSolveProblem::add_concentric2`]
    /// and [`SketchResidualStrategy::Concentricity`].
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

    /// Equate the projected spatial point with a planar circle or arc center in workplane
    /// coordinates. Radius and arc endpoints do not enter the center equations. See
    /// [`SketchSolveProblem::add_projected_point_concentric3`] and
    /// [`SketchResidualStrategy::ProjectedConcentricity`].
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

    /// Require two segments to have the same squared length after projection into a unit
    /// workplane. Their spatial lengths may differ. See
    /// [`SketchSolveProblem::add_projected_equal_length_lines3`] and
    /// [`SketchResidualStrategy::SquaredProjectedLineLengthEquality`].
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

    /// Compare the squared length of a projected segment with the squared radius of a planar
    /// circle or arc. Lowering checks the unit frame. The metric alone admits either radius sign.
    /// See [`SketchSolveProblem::add_projected_line_radius_equality3`] and
    /// [`SketchResidualStrategy::SquaredProjectedLineRadiusEquality`].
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

    /// Bound the length of a spatial segment in workplane coordinates. Present bounds guard the
    /// frame and give inclusive squared inequalities. Omitting both bounds validates the
    /// references without adding a metric row. See
    /// [`SketchSolveProblem::add_projected_line_length_range3`] and
    /// [`SketchResidualStrategy::BoundedSquaredProjectedLineLength`].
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

    /// Set the ratio of the projected segment lengths to `numerator / denominator`.
    /// Lowering needs structural evidence of a nonnegative numerator and positive
    /// denominator. The second segment must retain positive projected length.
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

    /// Set the ratio of the separations of the first and second point pairs in workplane
    /// coordinates to `numerator / denominator`. Lowering needs structural evidence of a
    /// nonnegative numerator and positive denominator. Each candidate must also have positive
    /// second length.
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

    /// Require the projected lengths to differ by the retained distance, longer minus shorter.
    /// Replay checks the unsquared distance for nonnegativity and selects the longer branch
    /// separately from the squared equality. A zero difference permits equal lengths.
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

    /// Require the projected point-pair distances to differ by the retained distance, longer minus
    /// shorter. Replay checks the unsquared distance for nonnegativity and selects the longer
    /// branch separately from the squared equality. A zero difference permits equal lengths.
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

    /// Match the projected distance between `a` and `b` with distance to the projected infinite
    /// line. The point pair may project to a single point. The supporting line must retain a
    /// nonzero projected direction.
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

    /// Compare the unsigned distances to the two projected infinite supports. Replay checks each
    /// projected direction for positive squared length as well as the squared distance equality.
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

/// Align lines with axes or relate planar and projected line directions.
pub mod orientation {
    use super::*;

    /// Equate the y coordinates of the endpoints of a planar segment. Preflight checks segment
    /// degeneracy separately. See [`SketchSolveProblem::add_horizontal`] and
    /// [`SketchResidualStrategy::CoordinateEquality`].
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

    /// Equate the x coordinates of the endpoints of a planar segment. Preflight checks segment
    /// degeneracy separately. See [`SketchSolveProblem::add_vertical`] and
    /// [`SketchResidualStrategy::CoordinateEquality`].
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

/// Constrain midpoints and reflections about axes, lines or a workplane.
pub mod symmetry {
    use super::*;

    /// Require twice each coordinate of the planar point to equal the sum of the endpoint
    /// coordinates. Coincident endpoints force the point to that common position.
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

    /// Reflect across `y = axis_y`. Replay equates X and requires the sum of the Y coordinates to
    /// equal twice the axis height.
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

    /// Reflect across `x = axis_x`. Replay equates Y and requires the sum of the X coordinates to
    /// equal twice the axis abscissa.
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

    /// Require the midpoint to lie on the infinite mirror line and the point displacement to be
    /// perpendicular to its direction. Replay requires a nonzero axis even for a point reflected
    /// to itself.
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

    /// Require mirror symmetry of two projected points across the projected infinite support. A
    /// collapsed projected axis fails even if the spatial segment is regular.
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

    /// Require the spatial midpoint to lie on the workplane and the displacement to be parallel to
    /// its unit normal. A point on the plane can be its own reflection.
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

/// Bound scalar parameters and express ordering with an optional separation margin.
pub mod ranges {
    use super::*;

    /// Register inclusive bounds on candidate values of one parameter. Lowering emits an
    /// inequality for each supplied bound. With both absent and the handle resolved,
    /// it records a reference-only row. See [the range payload](SketchConstraintKind::ParameterRange).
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

    /// Require the candidate value of `upper` to be at least that of `lower`.
    /// The [ordering payload](SketchConstraintKind::ParameterOrdering) retains both handles
    /// even if lowering later reports a missing parameter.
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

    /// Require `upper - lower >= margin` on candidate bindings. Lowering checks the
    /// retained margin before emitting the inequality. A negative or unresolved margin
    /// produces a [bound diagnostic](SketchConstraintKind::ParameterMargin).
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

/// Add a weighted proposal objective whose raw residual must vanish at exact replay.
pub mod objective {
    use super::*;

    /// Register a weighted objective whose residual is `parameter - target`.
    /// Candidate certification checks that residual for zero independently of the
    /// weight. See [the objective payload](SketchConstraintKind::StayNearParameter).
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
