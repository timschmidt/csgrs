//! Expected solver comparisons for the geometric terms in a sketch report.

use hypersolve::{ConstraintKind, SketchResidualFormKind};

/// Select the required comparison with zero independently of the emitted solver
/// row. A proposal consumes no row. Keep the match exhaustive so adding a new
/// guard requires choosing whether its boundary is included.
pub(super) fn comparison(kind: SketchResidualFormKind) -> Option<ConstraintKind> {
    use SketchResidualFormKind::*;
    match kind {
        TrueDistanceProposal
        | TrueProjectedDistanceProposal
        | ProjectedPointLineSignedDistancePositiveProposal
        | ProjectedPointLineSignedDistanceNegativeProposal
        | PointLineSignedDistancePositiveProposal
        | PointLineSignedDistanceNegativeProposal
        | CircleRadialDistanceProposal
        | TrueAngleProposal => None,
        StayNearParameter => Some(ConstraintKind::Soft),
        ParameterUpperBound
        | SquaredProjectedDistanceUpperBound
        | SquaredProjectedPointLineDistanceUpperBound
        | SquaredProjectedLineLengthUpperBound
        | SquaredDistanceUpperBound => Some(ConstraintKind::LessOrEqual),
        LineLengthDifferenceBranchPredicate
        | ParameterLowerBound
        | ParameterOrdering
        | ParameterMargin
        | SquaredProjectedDistanceLowerBound
        | SquaredProjectedPointLineDistanceLowerBound
        | SquaredProjectedLineLengthLowerBound
        | ProjectedLineLengthDifferenceBranchPredicate
        | ProjectedPointDistanceDifferenceBranchPredicate
        | LineArcSweepLengthBranchPredicate
        | ArcIncidenceSweepBranchPredicate
        | ArcIncidencePointBranchPredicate
        | ProjectedArcIncidenceSweepBranchPredicate
        | ProjectedArcIncidencePointBranchPredicate
        | ProjectedCubicCurveCubicCurveG2CurvatureSignPredicate
        | CubicCubicG2CurvatureSignPredicate
        | NonnegativeLengthDifference
        | NonnegativePointLineDistance
        | NonnegativeAngleDotProduct
        | NonnegativeCircleRadius
        | SquaredDistanceLowerBound => Some(ConstraintKind::GreaterOrEqual),
        DirectionSameOrientationPredicate
        | OrientedAngleSameBranchPredicate
        | ProjectedOrientedAngleSameBranchPredicate
        | ProjectedDirectionSameOrientationPredicate
        | TangentDotProductPredicate
        | ArcLineTangentOrientationPredicate
        | ProjectedArcLineTangentOrientationPredicate
        | ProjectedArcCubicCurveTangentOrientationPredicate
        | ProjectedArcCubicCurveSecondOrderOrientationPredicate
        | ArcArcTangentRadiusBranchPredicate
        | ArcCubicTangentOrientationPredicate
        | ArcCubicSecondOrderOrientationPredicate
        | CubicLineTangentDotProductPredicate
        | ProjectedCubicLineTangentDotProductPredicate
        | ProjectedCubicCurveLineTangentDotProductPredicate
        | ProjectedCubicCurveCubicCurveTangentDotProductPredicate
        | ProjectedCubicCurveCubicCurveG2TangentDotProductPredicate
        | CubicCubicTangentDotProductPredicate
        | CubicCubicG2TangentDotProductPredicate
        | PositiveDenominatorLengthSquared
        | PositiveDirectionLengthSquared
        | PositiveArcRadius
        | PositiveCircleRadius
        | PositiveCenterSeparationSquared => Some(ConstraintKind::GreaterThan),
        CoordinateDifference
        | SquaredLineLengthEqualityPolynomial
        | SquaredLineLengthRatioPolynomial
        | SquaredLineLengthDifferencePolynomial
        | RadiusDifference
        | DirectionCrossProductPolynomial
        | DirectionDotProductPolynomial
        | MidpointCoordinateDifference
        | AxisSymmetryMirrorSum
        | LineSymmetryMidpointOnAxisPolynomial
        | LineSymmetryPerpendicularOffsetPolynomial
        | SquaredDistancePolynomial
        | WorkplaneUnitQuaternionPolynomial
        | SquaredProjectedDistancePolynomial
        | SquaredProjectedEqualPointPointDistancesPolynomial
        | SquaredProjectedPointRadiusEqualityPolynomial
        | SquaredProjectedPointLineRadiusEqualityPolynomial
        | SquaredProjectedPointLineDistancePolynomial
        | SquaredProjectedLineLengthEqualityPolynomial
        | SquaredProjectedLineRadiusEqualityPolynomial
        | SquaredProjectedLineLengthRatioPolynomial
        | SquaredProjectedPointDistanceRatioPolynomial
        | SquaredProjectedLineLengthDifferencePolynomial
        | SquaredProjectedPointDistanceDifferencePolynomial
        | LineArcLengthEndpointRadiusPolynomial
        | LineArcLengthTranscendentalEquality
        | LineArcSweepLengthTranscendentalEquality
        | ProjectedLineArcSweepLengthTranscendentalEquality
        | SquaredProjectedLineLengthPointLineDistancePolynomial
        | SquaredProjectedPointDistancePointLineDistancePolynomial
        | SquaredProjectedEqualPointLineDistancesPolynomial
        | SquaredPointLineDistancePolynomial
        | SquaredCircleIncidencePolynomial
        | PointLineIncidencePolynomial
        | ProjectedPointLineIncidencePolynomial
        | ProjectedLineCircleTangencyPolynomial
        | CircleCircleTangencyPolynomial
        | ConcentricCenterCoordinatePolynomial
        | ProjectedConcentricCenterCoordinatePolynomial
        | ArcIncidenceEndpointRadiusPolynomial
        | ArcIncidencePointRadiusPolynomial
        | ProjectedCircleIncidencePolynomial
        | ProjectedArcIncidenceEndpointRadiusPolynomial
        | ProjectedArcIncidencePointRadiusPolynomial
        | SquaredCosineAnglePolynomial
        | OrientedAngleVectorCollinearityPolynomial
        | ProjectedOrientedAngleVectorCollinearityPolynomial
        | ProjectedDirectionCrossProductPolynomial
        | ProjectedDirectionDotProductPolynomial
        | TangentCrossProductPredicate
        | ArcLineTangentEndpointRadiusPolynomial
        | ArcLineTangentEndpointIncidencePolynomial
        | ArcLineTangentRadiusPerpendicularPolynomial
        | ProjectedArcLineTangentEndpointRadiusPolynomial
        | ProjectedArcLineTangentEndpointIncidencePolynomial
        | ProjectedArcLineTangentRadiusPerpendicularPolynomial
        | ProjectedArcCubicCurveTangentEndpointRadiusPolynomial
        | ProjectedArcCubicCurveTangentEndpointIncidencePolynomial
        | ProjectedArcCubicCurveTangentRadiusPerpendicularPolynomial
        | ProjectedArcCubicCurveSecondOrderEndpointRadiusPolynomial
        | ProjectedArcCubicCurveSecondOrderEndpointIncidencePolynomial
        | ProjectedArcCubicCurveSecondOrderRadiusPerpendicularPolynomial
        | ProjectedArcCubicCurveSecondOrderContactPolynomial
        | ArcArcTangentEndpointRadiusPolynomial
        | ArcArcTangentEndpointIncidencePolynomial
        | ArcArcTangentRadiusCrossProductPredicate
        | ArcCubicTangentEndpointRadiusPolynomial
        | ArcCubicTangentEndpointIncidencePolynomial
        | ArcCubicTangentRadiusPerpendicularPolynomial
        | ArcCubicSecondOrderEndpointRadiusPolynomial
        | ArcCubicSecondOrderEndpointIncidencePolynomial
        | ArcCubicSecondOrderRadiusPerpendicularPolynomial
        | ArcCubicSecondOrderContactPolynomial
        | CubicLineTangentEndpointIncidencePolynomial
        | CubicLineTangentCrossProductPredicate
        | ProjectedCubicLineTangentEndpointIncidencePolynomial
        | ProjectedCubicLineTangentCrossProductPredicate
        | ProjectedCubicCurveLineTangentEndpointIncidencePolynomial
        | ProjectedCubicCurveLineTangentCrossProductPredicate
        | ProjectedCubicCurveCubicCurveTangentPointIncidencePolynomial
        | ProjectedCubicCurveCubicCurveTangentCrossProductPredicate
        | ProjectedCubicCurveCubicCurveC2PointPolynomial
        | ProjectedCubicCurveCubicCurveC2FirstDerivativePolynomial
        | ProjectedCubicCurveCubicCurveC2SecondDerivativePolynomial
        | ProjectedCubicCurveCubicCurveG2PointIncidencePolynomial
        | ProjectedCubicCurveCubicCurveG2TangentCrossProductPredicate
        | ProjectedCubicCurveCubicCurveG2CurvatureMagnitudePolynomial
        | CubicCubicTangentPointIncidencePolynomial
        | CubicCubicTangentCrossProductPredicate
        | CubicCubicG2PointIncidencePolynomial
        | CubicCubicG2TangentCrossProductPredicate
        | CubicCubicG2CurvatureMagnitudePolynomial
        | CubicCubicC2PointPolynomial
        | CubicCubicC2FirstDerivativePolynomial
        | CubicCubicC2SecondDerivativePolynomial
        | WorkplaneSymmetryMidpointPlanePolynomial
        | WorkplaneSymmetryNormalOffsetPolynomial
        | ProjectedLineSymmetryMidpointOnAxisPolynomial
        | ProjectedLineSymmetryPerpendicularOffsetPolynomial
        | CubicBezierIncidencePolynomial
        | ProjectedCubicBezierIncidencePolynomial
        | ProjectedCubicCurveIncidencePolynomial
        | SquaredLineLengthPointLineDistancePolynomial
        | SquaredEqualPointLineDistancesPolynomial => Some(ConstraintKind::Equality),
    }
}
