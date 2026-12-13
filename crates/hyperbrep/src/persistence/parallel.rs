//! Lossless procedural source records; replay uses Hypercurve's strict admission.

use hypercurve::{
    BezierParallel2, BezierParallelSource2, BezierParameterRange2, CubicBezier2, QuadraticBezier2,
};

use super::*;

/// Original Bézier support of a signed parallel or a selected point on it.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawParallelSource {
    /// Degree-two polynomial in Bernstein form.
    Quadratic(
        /// Cartesian control pairs in increasing Bernstein index.
        Box<[[Real; 2]; 3]>,
    ),
    /// Degree-three polynomial in Bernstein form.
    Cubic(
        /// Cartesian control pairs in increasing Bernstein index.
        Box<[[Real; 2]; 4]>,
    ),
    /// Rational Bézier span retaining its projective controls.
    Rational {
        /// Weighted x, weighted y and weight, including controls of weight zero.
        homogeneous_controls: Vec<[Real; 3]>,
    },
}

/// Selected interval and traversal on the original signed normal parallel.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) struct RawParallelPcurve {
    /// Support whose tangent determines the left normal.
    pub(super) source: RawParallelSource,
    /// Signed left offset in the source orientation, before traversal reversal.
    pub(super) distance: Real,
    /// Lower and upper source parameters, possibly referencing shared selections.
    pub(super) range: [RawParameter; 2],
    /// Traverse the admitted interval from upper to lower when set.
    pub(super) reversed: bool,
}

/// Copy the native control representation without dividing by projective weights.
pub(super) fn raw_parallel_source(source: &BezierParallelSource2) -> RawParallelSource {
    match source {
        BezierParallelSource2::Quadratic(source) => {
            RawParallelSource::Quadratic(Box::new(source.control_points().map(curve_point_array)))
        }
        BezierParallelSource2::Cubic(source) => {
            RawParallelSource::Cubic(Box::new(source.control_points().map(curve_point_array)))
        }
        BezierParallelSource2::Rational(source) => RawParallelSource::Rational {
            homogeneous_controls: source
                .homogeneous_controls()
                .iter()
                .map(|control| {
                    [
                        control.x().clone(),
                        control.y().clone(),
                        control.weight().clone(),
                    ]
                })
                .collect(),
        },
    }
}

impl RawParallelPcurve {
    /// Resolve both parameters, prove strict ordering and re-admit the entire
    /// oriented span under Hypercurve's regularity and denominator checks.
    pub(super) fn into_curve(self, graph: &SelectionGraph) -> Result<Curve2, PersistenceError> {
        let source = self.source.into_source()?;
        let [start, end] = self.range;
        let start = graph.bezier_parameter(start)?;
        let end = graph.bezier_parameter(end)?;
        if start.cmp_by_refinement(&end).map_err(GeometryError::from)? != std::cmp::Ordering::Less {
            return Err(GeometryError::InvalidParameterDomain.into());
        }
        let range = BezierParameterRange2::try_new(start, end).map_err(GeometryError::from)?;
        // The archive stores a definition, never the original regularity proof.
        // This rechecks the complete interval, including selected endpoints.
        Ok(Curve2::try_analytic_parallel(
            BezierParallel2::from_source(source, self.distance),
            if self.reversed {
                range.reversed()
            } else {
                range
            },
        )
        .map_err(GeometryError::from)?)
    }
}

impl RawParallelSource {
    /// Reconstruct polynomial controls directly. Rational sources retain their
    /// projective controls and require two finite endpoint projections.
    pub(super) fn into_source(self) -> Result<BezierParallelSource2, PersistenceError> {
        Ok(match self {
            RawParallelSource::Quadratic(points) => {
                let [a, b, c] = points.map(curve_point2);
                BezierParallelSource2::Quadratic(QuadraticBezier2::new(a, b, c))
            }
            RawParallelSource::Cubic(points) => {
                let [a, b, c, d] = points.map(curve_point2);
                BezierParallelSource2::Cubic(CubicBezier2::new(a, b, c, d))
            }
            RawParallelSource::Rational {
                homogeneous_controls,
            } => BezierParallelSource2::Rational(decode_rational_source(homogeneous_controls)?),
        })
    }
}
