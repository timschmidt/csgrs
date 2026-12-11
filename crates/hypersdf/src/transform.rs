//! Exact field transforms.
//!
//! `hypersdf` keeps transform nodes factored instead of baking coordinates
//! into expanded scalar expressions. A translation or affine frame can be
//! replayed by transforming the
//! exact query point or cell before invoking the child predicate, preserving
//! the child's certified topology route. General affine AABB replay uses
//! Arvo's per-axis interval accumulation, retaining exact `Real` endpoints
//! without materializing and transforming all eight corners.

use hyperlattice::{Matrix4, Vector4};
use hyperlimit::{Point3, PredicateOutcome};
use hyperreal::{Problem, Real, ZeroOneMinusOneStatus};

use crate::policy::{ConstructionEvidence, ConstructionResult};
use crate::status::{SdfGradientStatus, SdfLipschitzStatus, SdfMetricStatus};

/// Exact transform node supported by the first SDF expression core.
#[derive(Clone, Debug, PartialEq)]
pub enum SdfTransform {
    /// Translate the field in object space.
    ///
    /// The transformed field evaluates as `child(point - offset)`. A positive
    /// offset therefore moves the child shape in world space by `offset`.
    Translation {
        /// Exact world-space translation offset.
        offset: Point3,
    },
    /// Invertible affine transform represented by exact homogeneous matrices.
    ///
    /// The transformed field evaluates as `child(inverse * point)`. Both the
    /// source matrix and its exact inverse are retained so repeated
    /// classification does not rediscover the inverse at every query. Constructing
    /// this variant directly requires the caller to supply a matching inverse.
    Affine {
        /// Exact child-to-world affine matrix.
        matrix: Matrix4,
        /// Exact world-to-child affine matrix.
        inverse: Matrix4,
    },
}

impl SdfTransform {
    /// Construct a translation transform.
    pub const fn translation(offset: Point3) -> Self {
        Self::Translation { offset }
    }

    /// Construct an invertible affine transform.
    ///
    /// The supplied matrix and computed inverse must both have structurally
    /// recognized bottom rows `[0, 0, 0, 1]`.
    /// Projective transforms are deliberately rejected until the SDF model has
    /// explicit denominator-domain reports. The inverse is computed once using
    /// `hyperlattice` exact matrix inversion and retained with the transform.
    pub fn affine(matrix: Matrix4) -> Result<Self, SdfTransformError> {
        if !is_affine_matrix(&matrix) {
            return Err(SdfTransformError::NonAffineMatrix);
        }
        let inverse = matrix
            .clone()
            .inverse()
            .map_err(SdfTransformError::SingularMatrix)?;
        if !is_affine_matrix(&inverse) {
            return Err(SdfTransformError::NonAffineInverse);
        }
        Ok(Self::Affine { matrix, inverse })
    }

    /// Map a world-space point to child-object coordinates.
    pub fn inverse_point(&self, point: &Point3) -> Point3 {
        match self {
            Self::Translation { offset } => subtract_point(point, offset),
            Self::Affine { inverse, .. } => transform_point(inverse, point),
        }
    }

    /// Map a world-space AABB to child-object coordinates.
    pub fn inverse_aabb(&self, min: &Point3, max: &Point3) -> Option<(Point3, Point3)> {
        self.inverse_cell(min, max, &mut ConstructionEvidence::new())
            .ok()
    }

    /// Map the world cell while recording the strict endpoint comparisons used
    /// by each inverse affine row. Translation preserves the authored corner order.
    pub(crate) fn inverse_cell(
        &self,
        min: &Point3,
        max: &Point3,
        evidence: &mut ConstructionEvidence,
    ) -> ConstructionResult<(Point3, Point3)> {
        match self {
            Self::Translation { offset } => {
                Ok((subtract_point(min, offset), subtract_point(max, offset)))
            }
            Self::Affine { inverse, .. } => {
                let mut axis = |row: &[Real; 4]| {
                    evidence.affine_interval([&row[0], &row[1], &row[2]], &row[3], min, max)
                };
                let (lx, hx) = axis(&inverse.0[0])?;
                let (ly, hy) = axis(&inverse.0[1])?;
                let (lz, hz) = axis(&inverse.0[2])?;
                Ok((Point3::new(lx, ly, lz), Point3::new(hx, hy, hz)))
            }
        }
    }

    /// Classify or bound an inverse cell, carrying its construction evidence to
    /// the child's decision and preserving either operation's refinement request.
    pub(crate) fn query_inverse_cell<T>(
        &self,
        min: &Point3,
        max: &Point3,
        query: impl FnOnce(&Point3, &Point3) -> PredicateOutcome<T>,
    ) -> PredicateOutcome<T> {
        let mut evidence = ConstructionEvidence::new();
        let result = self
            .inverse_cell(min, max, &mut evidence)
            .and_then(|(a, b)| evidence.consume(query(&a, &b)));
        evidence.finish(result)
    }

    /// Return all exact parameters carried by the transform.
    pub fn parameters(&self) -> Vec<&Real> {
        match self {
            Self::Translation { offset } => vec![&offset.x, &offset.y, &offset.z],
            Self::Affine { matrix, inverse } => matrix
                .0
                .iter()
                .flatten()
                .chain(inverse.0.iter().flatten())
                .collect(),
        }
    }

    /// Return the metric status after applying this transform to a child field.
    pub const fn metric_status(&self, child: SdfMetricStatus) -> SdfMetricStatus {
        match self {
            Self::Translation { .. } => child,
            Self::Affine { .. } => child.csg_pair(SdfMetricStatus::SignEquivalent),
        }
    }

    /// Both coordinate maps preserve the child's structural gradient class.
    /// The point evaluator applies the transpose of the stored inverse linear
    /// block to a certified child derivative at the inverse query point.
    pub const fn gradient_status(&self, child: SdfGradientStatus) -> SdfGradientStatus {
        child
    }

    /// Return the Lipschitz status after applying this transform to a child field.
    pub const fn lipschitz_status(&self, child: SdfLipschitzStatus) -> SdfLipschitzStatus {
        match self {
            Self::Translation { .. } => child,
            Self::Affine { .. } => SdfLipschitzStatus::LocalOnly,
        }
    }
}

/// Construction error for exact SDF transforms.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SdfTransformError {
    /// The supplied matrix is not a homogeneous affine transform.
    NonAffineMatrix,
    /// The exact matrix inverse could not be constructed.
    SingularMatrix(
        /// Failure returned by inversion of the supplied homogeneous matrix.
        Problem,
    ),
    /// The inverse did not retain affine homogeneous form.
    NonAffineInverse,
}

/// Apply the inverse translation independently to each coordinate.
fn subtract_point(point: &Point3, offset: &Point3) -> Point3 {
    Point3::new(
        &point.x - &offset.x,
        &point.y - &offset.y,
        &point.z - &offset.z,
    )
}

/// Require structural zeroes and one in the homogeneous bottom row.
fn is_affine_matrix(matrix: &Matrix4) -> bool {
    matches!(
        (
            matrix.0[3][0].zero_one_or_minus_one(),
            matrix.0[3][1].zero_one_or_minus_one(),
            matrix.0[3][2].zero_one_or_minus_one(),
            matrix.0[3][3].zero_one_or_minus_one(),
        ),
        (
            ZeroOneMinusOneStatus::Zero,
            ZeroOneMinusOneStatus::Zero,
            ZeroOneMinusOneStatus::Zero,
            ZeroOneMinusOneStatus::One
        )
    )
}

/// Apply the retained inverse matrix to a point with homogeneous weight one.
fn transform_point(matrix: &Matrix4, point: &Point3) -> Point3 {
    let transformed = matrix.transform_vec4_point(&Vector4([
        point.x.clone(),
        point.y.clone(),
        point.z.clone(),
        Real::one(),
    ]));
    Point3::new(
        transformed.0[0].clone(),
        transformed.0[1].clone(),
        transformed.0[2].clone(),
    )
}
