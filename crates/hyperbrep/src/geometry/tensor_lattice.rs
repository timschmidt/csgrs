//! Recognize affine control grids without exporting a second copy of the net.
//! The grid fixes a supporting plane. Weights determine whether its native
//! parameters also give a constant Jacobian.

use super::*;
use crate::reservation::collect_geometry;

/// One validated parameter interval and its control positions on the unit interval.
struct Axis<'a> {
    /// First active knot, or an implicit zero for a Bézier axis.
    start: Option<&'a Real>,
    /// Positive difference between the native endpoints.
    span: Real,
    /// Normalized Bernstein or Greville positions, in control order.
    coordinates: Vec<Real>,
}

/// Exact position of one control on a positive-degree Bernstein axis.
/// Keep the same division for stored lattices and streamed cap comparisons.
fn bernstein_coordinate(index: usize, degree: &Real) -> GeometryResult<Real> {
    (Real::from(u128::try_from(index).expect("usize is representable as u128")) / degree)
        .map_err(GeometryError::Numeric)
}

impl<'a> Axis<'a> {
    /// Equally spaced positions for a Bézier axis with at least two controls.
    /// Propagate a refused coordinate buffer or a failed exact quotient.
    fn bernstein(count: usize) -> GeometryResult<Self> {
        let degree = Real::from(u128::try_from(count - 1).expect("usize is representable as u128"));
        let coordinates =
            collect_geometry((0..count).map(|index| bernstein_coordinate(index, &degree)))?;
        Ok(Self {
            start: None,
            span: Real::one(),
            coordinates,
        })
    }

    /// Average the next degree knots at each control on a positive-degree
    /// clamped axis and normalize by its active span. Return storage or
    /// arithmetic failures before making the lattice available.
    fn greville(count: usize, degree: usize, knots: &'a [Real]) -> GeometryResult<Self> {
        let start = &knots[degree];
        let span = &knots[count] - start;
        let degree_scalar =
            Real::from(u128::try_from(degree).expect("usize is representable as u128"));
        let coordinates = collect_geometry((0..count).map(|index| {
            let sum = knots[index + 1..=index + degree]
                .iter()
                .fold(Real::zero(), |sum, knot| sum + knot);
            let greville = (sum / &degree_scalar).map_err(GeometryError::Numeric)?;
            ((greville - start) / &span).map_err(GeometryError::Numeric)
        }))?;
        Ok(Self {
            start: Some(start),
            span,
            coordinates,
        })
    }
}

/// Borrow the validated rectangular net and keep one coordinate per row and column.
struct TensorLattice<'a> {
    /// Spatial controls indexed first by row, then by column.
    controls: &'a [Vec<Point3>],
    /// Positive projective weights in the same order as the controls.
    weights: &'a [Vec<Real>],
    /// Parameter along each row.
    u: Axis<'a>,
    /// Parameter down each column.
    v: Axis<'a>,
}

/// Independent displacements from the first corner along the normalized axes.
struct GridBasis {
    /// Displacement across the first row.
    u: Vector3,
    /// Displacement down the first column.
    v: Vector3,
    /// Squared parallelogram area, sufficient to test independence without a root.
    cross_squared: Real,
}

impl TensorLattice<'_> {
    /// Check every control against the frame from three corners. Return
    /// no basis for a collapsed or mismatched grid. Strict predicate
    /// failures propagate independently of the weight tests.
    fn basis(&self) -> GeometryResult<Option<GridBasis>> {
        let origin = &self.controls[0][0];
        let u = &self.controls[0][self.controls[0].len() - 1] - origin;
        let v = &self.controls[self.controls.len() - 1][0] - origin;
        let cross_squared = u.cross(&v).norm_squared();
        if decided_order(compare_reals(
            &cross_squared,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Greater
        {
            return Ok(None);
        }
        for (row, t) in self.controls.iter().zip(&self.v.coordinates) {
            for (point, s) in row.iter().zip(&self.u.coordinates) {
                let expected = origin.clone() + u.clone() * s + v.clone() * t;
                if !points_equal(point, &expected)? {
                    return Ok(None);
                }
            }
        }
        Ok(Some(GridBasis {
            u,
            v,
            cross_squared,
        }))
    }
}

impl Surface {
    /// Build the two normalized axes for a tensor. Non-tensors have no
    /// lattice. If either axis fails, drop both and leave the surface reusable.
    fn tensor_lattice(&self) -> GeometryResult<Option<TensorLattice<'_>>> {
        let lattice = match &self.data.geometry {
            SurfaceGeometry::RationalBezier(surface) => TensorLattice {
                controls: &surface.control_points,
                weights: &surface.weights,
                u: Axis::bernstein(surface.control_points[0].len())?,
                v: Axis::bernstein(surface.control_points.len())?,
            },
            SurfaceGeometry::Nurbs(surface) => TensorLattice {
                controls: &surface.control_points,
                weights: &surface.weights,
                u: Axis::greville(
                    surface.control_points[0].len(),
                    surface.u_degree,
                    &surface.u_knots,
                )?,
                v: Axis::greville(
                    surface.control_points.len(),
                    surface.v_degree,
                    &surface.v_knots,
                )?,
            },
            _ => return Ok(None),
        };
        Ok(Some(lattice))
    }

    /// Recover a plane in the original tensor parameters only for constant
    /// weights and a verified affine grid. Undo both knot-domain shifts and
    /// scales. Return no plane for other charts and propagate storage,
    /// arithmetic and strict predicate failures.
    pub(crate) fn affine_parameter_plane(&self) -> GeometryResult<Option<Self>> {
        let Some(grid) = self.tensor_lattice()? else {
            return Ok(None);
        };
        let u_start = grid.u.start.cloned().unwrap_or_else(Real::zero);
        let v_start = grid.v.start.cloned().unwrap_or_else(Real::zero);
        if !tensor_weights_are_constant(grid.weights)? {
            return Ok(None);
        }
        let Some(basis) = grid.basis()? else {
            return Ok(None);
        };
        let u = divide_vector_by_real(basis.u, &grid.u.span)?;
        let v = divide_vector_by_real(basis.v, &grid.v.span)?;
        let origin = grid.controls[0][0].clone() - u.clone() * &u_start - v.clone() * &v_start;
        Ok(Some(Self::plane(origin, u, v)?))
    }

    /// Recognize the spatial grid for cap and area queries. Record both
    /// weight tests even when the chart is nonlinear. Other supports and
    /// failed grid matches give no certificate. An undecided predicate,
    /// failed arithmetic or refused axis buffer returns an error.
    pub(crate) fn affine_tensor_image(&self) -> GeometryResult<Option<AffineTensorImage>> {
        let Some(grid) = self.tensor_lattice()? else {
            return Ok(None);
        };
        let constant_weights = tensor_weights_are_constant(grid.weights)?;
        let separable_weights = tensor_weights_are_separable(grid.weights)?;
        let Some(basis) = grid.basis()? else {
            return Ok(None);
        };
        Ok(Some(AffineTensorImage {
            spatial_area: basis.cross_squared.sqrt().map_err(GeometryError::Numeric)?,
            parameter_area: &grid.u.span * &grid.v.span,
            constant_weights,
            separable_weights,
        }))
    }

    /// Check a curved prism cap against a supplied unit-square chart.
    /// Only constant-weight Bézier patches qualify here. Compare controls
    /// in row order until the first mismatch or arithmetic or predicate
    /// failure, without constructing an independent frame.
    pub(crate) fn bezier_chart_matches_frame(
        &self,
        origin: &Point3,
        u: &Vector3,
        v: &Vector3,
    ) -> GeometryResult<bool> {
        let SurfaceGeometry::RationalBezier(surface) = &self.data.geometry else {
            return Ok(false);
        };
        if !tensor_weights_are_constant(&surface.weights)? {
            return Ok(false);
        }
        let control_points = &surface.control_points;
        let column_span = Real::from(
            u128::try_from(control_points[0].len() - 1).expect("usize is representable as u128"),
        );
        let row_span = Real::from(
            u128::try_from(control_points.len() - 1).expect("usize is representable as u128"),
        );
        for (row_index, row) in control_points.iter().enumerate() {
            let t = bernstein_coordinate(row_index, &row_span)?;
            for (column_index, point) in row.iter().enumerate() {
                let s = bernstein_coordinate(column_index, &column_span)?;
                if !points_equal(point, &(origin.clone() + u.clone() * &s + v.clone() * &t))? {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }
}

/// Parallelogram spanned by a verified affine control grid, together
/// with the weight tests needed to interpret a trim in its chart.
pub(crate) struct AffineTensorImage {
    /// Norm of the cross product of the spatial grid axes.
    spatial_area: Real,
    /// Product of the native parameter spans before trimming.
    parameter_area: Real,
    /// Equal weights establish an affine parameterization.
    constant_weights: bool,
    /// Rank one permits independent rational changes of speed.
    separable_weights: bool,
}

impl AffineTensorImage {
    /// Scale the unsigned doubled trim area by the constant Jacobian for
    /// uniform weights. With positive rank-one weights the two axes may
    /// run at variable speeds, so use the parallelogram only for full
    /// coverage. The caller supplies validated, nonoverlapping trims inside
    /// the native domain. Return `None` when these shortcuts do not apply.
    /// Arithmetic failures and undecided comparisons propagate to the caller.
    pub(crate) fn trim_area(self, parameter_double_area: &Real) -> GeometryResult<Option<Real>> {
        if self.constant_weights {
            let double_area = (parameter_double_area * self.spatial_area / self.parameter_area)
                .map_err(GeometryError::Numeric)?;
            return Ok(Some(
                (double_area / Real::from(2)).map_err(GeometryError::Numeric)?,
            ));
        }
        if !self.separable_weights
            || !strict_values_equal(
                parameter_double_area,
                &(Real::from(2) * &self.parameter_area),
            )?
        {
            return Ok(None);
        }
        Ok(Some(self.spatial_area))
    }
}

/// Compare every weight to the first by strict value equality.
/// Reject missing first entries and propagate undecided comparisons.
fn tensor_weights_are_constant(weights: &[Vec<Real>]) -> GeometryResult<bool> {
    let Some(first) = weights.first().and_then(|row| row.first()) else {
        return Ok(false);
    };
    for weight in weights.iter().flatten().skip(1) {
        if !strict_values_equal(weight, first)? {
            return Ok(false);
        }
    }
    Ok(true)
}

/// Test a positive rectangular weight matrix for rank one using
/// cross products with the first row and column. Positivity makes
/// the first entry a valid pivot. Reject empty or ragged inputs.
fn tensor_weights_are_separable(weights: &[Vec<Real>]) -> GeometryResult<bool> {
    let Some(first_row) = weights.first() else {
        return Ok(false);
    };
    let Some(first) = first_row.first() else {
        return Ok(false);
    };
    if weights.iter().any(|row| row.len() != first_row.len()) {
        return Ok(false);
    }
    // These cross-products prove that the positive weight matrix has rank one
    // without choosing a potentially expression-expanding quotient.
    for row in weights.iter().skip(1) {
        for (weight, first_row_weight) in row.iter().zip(first_row) {
            if !strict_values_equal(&(weight * first), &(&row[0] * first_row_weight))? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}
