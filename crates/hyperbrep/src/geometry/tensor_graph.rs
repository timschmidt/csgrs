//! A rational Bézier tensor as an exact graph over a planar base.
//!
//! A frame `(origin, u, v, d)` decomposes `p - origin = a u + b v + c d` with
//! exact triple products. For a positive-weight tensor, a positive corner height
//! and an empty height-zero set certify that the patch lies strictly above
//! the base plane. An injective rational map `(a, b)` on the unit square
//! makes the patch a graph over its projection. Heights are compared exactly at the selected preimage
//! of `(a, b)`, found as a complete common zero of two pullbacks.

use super::*;
use crate::reservation::{collect_geometry, geometry_table, geometry_vec, push_geometry};
use hypercurve::{Axis2, RationalMap2};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::{bivariate_add, bivariate_scale, bivariate_subtract};

/// The frame-coordinate pullbacks `(A, B, C)` of a tensor: numerators over
/// `W` of `a`, `b` and `c`, scaled by the frame determinant.
struct FramePullbacks {
    /// Dot products of the homogeneous displacement with the three cofactor vectors.
    coordinates: [BivariatePolynomial; 3],
    /// Original common weight polynomial of the validated tensor.
    weight: BivariatePolynomial,
    /// Signed triple product of the ordered frame vectors.
    determinant: Real,
}

impl FramePullbacks {
    /// Signed determinant Aᵤ Bᵥ − Aᵥ Bᵤ for the two scaled frame numerators.
    /// With constant weight the area and volume integrals divide out
    /// the square of the common scale. This omits derivatives of W.
    fn projection_jacobian(&self) -> BivariatePolynomial {
        use hypersolve::CurveResultantParameter;
        use hypersolve::bivariate_arithmetic::{
            bivariate_multiply, bivariate_parameter_derivative,
        };
        let [a, b, _] = &self.coordinates;
        bivariate_subtract(
            &bivariate_multiply(
                &bivariate_parameter_derivative(a, CurveResultantParameter::First),
                &bivariate_parameter_derivative(b, CurveResultantParameter::Second),
            ),
            &bivariate_multiply(
                &bivariate_parameter_derivative(a, CurveResultantParameter::Second),
                &bivariate_parameter_derivative(b, CurveResultantParameter::First),
            ),
        )
    }
}

/// Make an owned argument for the consuming polynomial operations.
/// Preserve the ragged coefficient grid and propagate row or table refusal.
fn copy_pullback(source: &BivariatePolynomial) -> GeometryResult<BivariatePolynomial> {
    Ok(BivariatePolynomial::new(tensor::copy_net(
        &source.coefficients,
    )?))
}

/// Express a patch in the supplied frame without dividing its homogeneous coordinates.
/// A singular frame is unsupported and an undecided determinant propagates.
fn frame_pullbacks(
    patch: &RationalBezierSurface,
    origin: &Point3,
    u: &Vector3,
    v: &Vector3,
    d: &Vector3,
) -> GeometryResult<FramePullbacks> {
    let determinant = u.dot(&v.cross(d));
    if decided_order(compare_reals(
        &determinant,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? == Ordering::Equal
    {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let [x, y, z, weight] = surface_point::tensor_coefficients(patch.homogeneous_controls()?);
    let shift = |coordinate: &BivariatePolynomial, offset: &Real| -> GeometryResult<_> {
        Ok(bivariate_subtract(
            coordinate,
            &bivariate_scale(copy_pullback(&weight)?, offset),
        ))
    };
    let displacement = [
        shift(&x, &origin.x)?,
        shift(&y, &origin.y)?,
        shift(&z, &origin.z)?,
    ];
    // a det = (p - o).(v x d), b det = (p - o).(d x u), c det = (p - o).(u x v).
    let forms = [v.cross(d), d.cross(u), u.cross(v)];
    let project = |form: &Vector3| -> GeometryResult<_> {
        let mut sum = BivariatePolynomial::new(Vec::new());
        for (k, component) in displacement.iter().enumerate() {
            sum = bivariate_add(&sum, &bivariate_scale(copy_pullback(component)?, &form[k]));
        }
        Ok(sum)
    };
    let [a, b, c] = forms;
    let coordinates = [project(&a)?, project(&b)?, project(&c)?];
    Ok(FramePullbacks {
        coordinates,
        weight,
        determinant,
    })
}

/// Certify strict positivity by continuity on the closed square, checking the
/// origin first and then excluding every zero. A declined topology proof permits
/// a different certificate. A shared work or storage refusal reaches the caller.
fn positive_on_unit_square(polynomial: &BivariatePolynomial) -> GeometryResult<bool> {
    let corner = polynomial
        .coefficients
        .first()
        .and_then(|row| row.first())
        .cloned()
        .unwrap_or_else(Real::zero);
    if decided_order(compare_reals(
        &corner,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? != Ordering::Greater
    {
        return Ok(false);
    }
    let zeros = match implicit_tensor::unit_square_zeros(polynomial) {
        Ok(zeros) => zeros,
        Err(error) if error.is_resource_failure() => return Err(error),
        Err(_) => return Ok(false),
    };
    Ok(zeros.curves.is_empty() && zeros.points.is_empty())
}

impl Surface {
    /// Whether this positive-weight rational Bézier tensor is certified as a
    /// graph strictly above the base plane. Check the sign of the homogeneous
    /// height numerator across the closed square before certifying injectivity
    /// of the projection. A declined certificate permits a profile-local proof.
    pub(crate) fn certify_tensor_graph(
        &self,
        origin: &Point3,
        u: &Vector3,
        v: &Vector3,
        d: &Vector3,
    ) -> GeometryResult<bool> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return Ok(false);
        };
        let pullbacks = frame_pullbacks(patch, origin, u, v, d)?;
        // c = C / (det W) with W > 0: c > 0 on the square iff det C > 0 there.
        let [_, _, height] = pullbacks.coordinates;
        let height = bivariate_scale(height, &pullbacks.determinant);
        if !positive_on_unit_square(&height)? {
            return Ok(false);
        }
        self.certify_tensor_projection(origin, u, v, d)
    }

    /// Whether the projection `(a, b)` of this positive-weight rational
    /// Bézier tensor onto the frame's base plane is certified injective on
    /// the unit square. A failed sufficient injectivity test permits another proof.
    /// Invalid map data and resource failures propagate.
    pub(crate) fn certify_tensor_projection(
        &self,
        origin: &Point3,
        u: &Vector3,
        v: &Vector3,
        d: &Vector3,
    ) -> GeometryResult<bool> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return Ok(false);
        };
        let pullbacks = frame_pullbacks(patch, origin, u, v, d)?;
        // (a, b) = (A, B) / (det W); the positive weight is the denominator.
        let inverse = (Real::one() / &pullbacks.determinant).map_err(GeometryError::Numeric)?;
        let [a, b, _] = pullbacks.coordinates;
        let map = RationalMap2::new(
            [bivariate_scale(a, &inverse), bivariate_scale(b, &inverse)],
            pullbacks.weight,
        );
        let rectangle = resolve_planar_classification(hypercurve::Aabb2::from_points(&[
            CurvePoint2::new(Real::zero(), Real::zero()),
            CurvePoint2::new(Real::one(), Real::one()),
        ]))?;
        implicit_tensor::certify_projection(&map, &rectangle)
    }

    /// Whether two rational Bézier tensors have exactly equal controls and
    /// weights; `false` also covers undecided comparisons and other families.
    pub(crate) fn same_rational_tensor(&self, other: &Self) -> GeometryResult<bool> {
        let (SurfaceGeometry::RationalBezier(a), SurfaceGeometry::RationalBezier(b)) =
            (&self.data.geometry, &other.data.geometry)
        else {
            return Ok(false);
        };
        if a.control_points.len() != b.control_points.len()
            || a.control_points
                .iter()
                .zip(&b.control_points)
                .any(|(x, y)| x.len() != y.len())
        {
            return Ok(false);
        }
        let equal = |x: &Real, y: &Real| {
            matches!(
                compare_reals(x, y, crate::STRICT_PREDICATES),
                PredicateOutcome::Decided {
                    value: Ordering::Equal,
                    ..
                }
            )
        };
        for (row_a, row_b) in a.control_points.iter().zip(&b.control_points) {
            for (p, q) in row_a.iter().zip(row_b) {
                if !(equal(&p.x, &q.x) && equal(&p.y, &q.y) && equal(&p.z, &q.z)) {
                    return Ok(false);
                }
            }
        }
        for (row_a, row_b) in a.weights.iter().zip(&b.weights) {
            for (x, y) in row_a.iter().zip(row_b) {
                if !equal(x, y) {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// For a certified tensor graph, the exact order of `c` against the
    /// graph's height over the base point `(a, b)`, or `None` when `(a, b)` has
    /// no preimage on the unit square. The preimage is the complete common
    /// zero of the pullbacks `A - a det W` and `B - b det W`.
    /// Keep the first witness by injectivity, but finish both point
    /// scans and every crossing so later failures still propagate.
    pub(crate) fn tensor_graph_height_order(
        &self,
        frame: (&Point3, &Vector3, &Vector3, &Vector3),
        a: &Real,
        b: &Real,
        c: &Real,
    ) -> GeometryResult<Option<Ordering>> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return Err(GeometryError::UnsupportedIntersection);
        };
        let (origin, u, v, d) = frame;
        let pullbacks = frame_pullbacks(patch, origin, u, v, d)?;
        let scaled_weight = bivariate_scale(pullbacks.weight, &pullbacks.determinant);
        let first = bivariate_subtract(
            &pullbacks.coordinates[0],
            &bivariate_scale(copy_pullback(&scaled_weight)?, a),
        );
        let second = bivariate_subtract(
            &pullbacks.coordinates[1],
            &bivariate_scale(copy_pullback(&scaled_weight)?, b),
        );
        let first_zeros = implicit_tensor::unit_square_zeros(&first)?;
        let second_zeros = implicit_tensor::unit_square_zeros(&second)?;
        let unit = Real::one();
        let one = || -> GeometryResult<_> {
            Ok(BivariatePolynomial::new(geometry_vec([geometry_vec([
                unit.clone(),
            ])?])?))
        };
        let mut preimage = None;
        for point in &first_zeros.points {
            if point
                .rational_form(copy_pullback(&second)?, one()?)?
                .compare_to_real(&Real::zero())?
                == Ordering::Equal
            {
                preimage.get_or_insert_with(|| point.clone());
            }
        }
        for point in &second_zeros.points {
            if point
                .rational_form(copy_pullback(&first)?, one()?)?
                .compare_to_real(&Real::zero())?
                == Ordering::Equal
            {
                preimage.get_or_insert_with(|| point.clone());
            }
        }
        for curve in &first_zeros.curves {
            for other in &second_zeros.curves {
                let crossing = implicit_tensor::isolated_crossings(curve, other)?;
                if preimage.is_none() {
                    preimage = crossing
                        .contacts()
                        .first()
                        .map(|contact| contact.point().clone());
                }
            }
        }
        let Some(preimage) = preimage else {
            return Ok(None);
        };
        let [_, _, height] = pullbacks.coordinates;
        let height = preimage.rational_form(height, scaled_weight)?;
        Ok(Some(height.compare_to_real(c)?.reverse()))
    }
}

/// Multiply ascending coefficient arrays without trimming structural zeros.
/// An empty array denotes zero. Check the full convolution buffer before
/// starting the ordered products.
fn univariate_product(a: &[Real], b: &[Real]) -> GeometryResult<Vec<Real>> {
    if a.is_empty() || b.is_empty() {
        return Ok(Vec::new());
    }
    let length = a
        .len()
        .checked_add(b.len() - 1)
        .ok_or(GeometryError::Numeric(hyperreal::Problem::OutOfRange))?;
    let mut product = geometry_table(std::iter::repeat_n(Real::zero(), length))?;
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            product[i + j] = &product[i + j] + x * y;
        }
    }
    Ok(product)
}

/// One oriented boundary piece of a tensor-graph top in its UV chart.
pub(crate) enum GraphTrim {
    /// Integrate along the affine interpolation between two UV points.
    Line(
        /// First endpoint in boundary traversal order.
        CurvePoint2,
        /// Last endpoint in boundary traversal order.
        CurvePoint2,
    ),
    /// Use the circle’s directed sweep in the tensor chart.
    Arc(
        /// Exact center, endpoints and traversal of the arc.
        hypercurve::CircularArc2,
    ),
    /// Compose the integrand with a polynomial parameterization.
    Graph(
        /// Selected source interval and its image in the tensor chart.
        GraphPiece,
    ),
}

/// A polynomial-graph trim as image coordinates `(u(t), v(t))`, polynomials
/// in the source graph parameter `t` (ascending coefficients), from `t0` to
/// `t1` along the trim's direction.
pub(crate) struct GraphPiece {
    /// First UV coordinate in ascending powers of the source parameter.
    u: Vec<Real>,
    /// Second UV coordinate in ascending powers of the same parameter.
    v: Vec<Real>,
    /// Source parameter at the start of traversal.
    t0: Real,
    /// Source parameter at the end of traversal, possibly less than `t0`.
    t1: Real,
}

impl GraphPiece {
    /// `integral_{t0}^{t1} f(u(t), v(t)) dw(t)` for a bivariate polynomial
    /// `f`, with `w = u` for `Axis2::X` and `w = v` for `Axis2::Y`. The sign
    /// follows traversal. Refused coefficient or derivative storage and
    /// failed scalar division abort the whole integral.
    pub(crate) fn integral(
        &self,
        f: &BivariatePolynomial,
        differential: Axis2,
    ) -> GeometryResult<Real> {
        let power = |base: &[Real], exponent: usize| {
            (0..exponent).try_fold(geometry_vec([Real::one()])?, |value, _| {
                univariate_product(&value, base)
            })
        };
        let mut composed = Vec::<Real>::new();
        for (i, row) in f.coefficients.iter().enumerate() {
            for (j, coefficient) in row.iter().enumerate() {
                let term = univariate_product(&power(&self.u, i)?, &power(&self.v, j)?)?;
                if composed.len() < term.len() {
                    let zero = Real::zero();
                    while composed.len() < term.len() {
                        push_geometry(&mut composed, zero.clone())?;
                    }
                }
                for (k, value) in term.into_iter().enumerate() {
                    composed[k] = composed[k].clone() + value * coefficient;
                }
            }
        }
        let w = match differential {
            Axis2::X => &self.u,
            Axis2::Y => &self.v,
        };
        let derivative = geometry_table(
            w.iter()
                .enumerate()
                .skip(1)
                .map(|(k, value)| value.clone() * Real::from(k as i64)),
        )?;
        let integrand = univariate_product(&composed, &derivative)?;
        let evaluate = |t: &Real| -> GeometryResult<Real> {
            let (sum, _) = integrand.iter().enumerate().try_fold(
                (Real::zero(), Real::one()),
                |(sum, power), (k, value)| -> GeometryResult<_> {
                    let term = (value.clone() * &power * t / Real::from((k + 1) as i64))
                        .map_err(GeometryError::Numeric)?;
                    Ok((sum + term, power * t))
                },
            )?;
            Ok(sum)
        };
        Ok(evaluate(&self.t1)? - evaluate(&self.t0)?)
    }
}

/// `integral H(u, v) du` along a circular arc `u = a + r cos t`,
/// `v = b + r sin t`, from the exact directed sweep and the exact endpoint
/// cosines and sines. An unsupported sweep returns `None`. An undecided
/// sweep, invalid arc, numeric error or refused moment table propagates.
fn arc_u_integral(
    h: &BivariatePolynomial,
    arc: &hypercurve::CircularArc2,
) -> GeometryResult<Option<Real>> {
    let sweep = arc.directed_sweep_angle();
    #[cfg(test)]
    let sweep = crate::error::refusals::Query::Sweep.inject(sweep);
    let sweep = match sweep {
        Ok(sweep) => sweep,
        Err(hypercurve::ExactCurveError::Blocked(blocker))
            if blocker.reason() == hypercurve::UncertaintyReason::Unsupported =>
        {
            return Ok(None);
        }
        Err(error) => return Err(error.into()),
    };
    let sweep = if arc.is_clockwise() {
        -sweep.clone()
    } else {
        sweep.clone()
    };
    let radius = arc
        .radius_squared()
        .sqrt()
        .map_err(GeometryError::Numeric)?;
    let (a, b) = (arc.center().x().clone(), arc.center().y().clone());
    let unit = |value: Real| (value / &radius).map_err(GeometryError::Numeric);
    let c0 = unit(arc.start().x() - &a)?;
    let s0 = unit(arc.start().y() - &b)?;
    let c1 = unit(arc.end().x() - &a)?;
    let s1 = unit(arc.end().y() - &b)?;
    // H(a + r c, b + r s) * (-r s) as a polynomial in (c, s).
    let binomial = |n: usize, k: usize| -> GeometryResult<Real> {
        let mut value = Real::one();
        for i in 0..k {
            value = (value * Real::from((n - i) as i64) / Real::from((i + 1) as i64))
                .map_err(GeometryError::Numeric)?;
        }
        Ok(value)
    };
    /// Nonnegative integer powers in the expansion and endpoint terms.
    /// Power zero is one even on a coordinate axis.
    fn power(base: &Real, exponent: usize) -> Real {
        (0..exponent).fold(Real::one(), |value, _| value * base)
    }
    // A monomial (i,j) reaches every (p,q) with p ≤ i and 1 ≤ q ≤ j+1.
    // Column q-1 therefore exists precisely up to the longest source
    // row at or after p. Keep these ragged rows in increasing p order.
    let mut terms = reserved_geometry_buffer(h.coefficients.len())?;
    let mut width = 0;
    for row in h.coefficients.iter().rev() {
        width = width.max(row.len());
        terms.push(geometry_table((0..width).map(|_| Real::zero()))?);
    }
    terms.reverse();
    for (i, row) in h.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            for (k, target) in terms[..=i].iter_mut().enumerate() {
                for (l, entry) in target[..=j].iter_mut().enumerate() {
                    let value = coefficient.clone()
                        * binomial(i, k)?
                        * power(&a, i - k)
                        * power(&radius, k)
                        * binomial(j, l)?
                        * power(&b, j - l)
                        * power(&radius, l);
                    *entry = entry.clone() - value * &radius;
                }
            }
        }
    }
    // Once a coefficient contributes to the total, reuse its slot for
    // I(p,q) = ∫ cos(t)^p sin(t)^q dt. Row p-2 is at least as wide.
    // Only p=0,1 can need q=0, directly from the sweep or endpoint sines.
    /// Evaluate I(p,q) using completed rows and the current prefix.
    /// Column q-1 stores positive sine powers. Only I(0,0) and I(1,0)
    /// lie outside the table, so recursion stops after one base call.
    fn moment(
        p: usize,
        q: usize,
        ends: &[Real; 4],
        sweep: &Real,
        prior: &[Vec<Real>],
        prefix: &[Real],
    ) -> GeometryResult<Real> {
        let [c0, s0, c1, s1] = ends;
        let delta = |p, q| power(c1, p) * power(s1, q) - power(c0, p) * power(s0, q);
        let n = Real::from((p + q) as i64);
        match (p, q) {
            (0, 0) => Ok(sweep.clone()),
            (1, 0) => Ok(s1 - s0),
            (0, 1) => Ok(c0 - c1),
            (1, 1) => ((s1 * s1 - s0 * s0) / Real::from(2)).map_err(GeometryError::Numeric),
            _ if p >= 2 => {
                ((delta(p - 1, q + 1) + Real::from((p - 1) as i64) * &prior[p - 2][q - 1]) / n)
                    .map_err(GeometryError::Numeric)
            }
            _ => {
                let lower = if q == 2 {
                    moment(p, 0, ends, sweep, prior, prefix)?
                } else {
                    prefix[q - 3].clone()
                };
                ((Real::from((q - 1) as i64) * lower - delta(p + 1, q - 1)) / n)
                    .map_err(GeometryError::Numeric)
            }
        }
    }
    let ends = [c0, s0, c1, s1];
    let mut total = Real::zero();
    for p in 0..terms.len() {
        let (prior, rest) = terms.split_at_mut(p);
        let row = &mut rest[0];
        for j in 0..row.len() {
            let value = moment(p, j + 1, &ends, &sweep, prior, &row[..j])?;
            total += &row[j] * &value;
            row[j] = value;
        }
    }
    Ok(Some(total))
}

/// A native circular arc with the exact image and direction of a curve that
/// is a polynomial branch of a circle (`A(x² + y²) + Dx + Ey + F = 0`) under
/// a similarity view, with certified scalar endpoints; `None` otherwise. Used
/// for measurement only: the curve remains authoritative.
pub(crate) fn circular_arc_of(curve: &Curve2) -> GeometryResult<Option<hypercurve::CircularArc2>> {
    let original = curve
        .source_restriction()
        .map_or(curve, |(original, _, _)| original);
    let Some(branch) = original.polynomial_branch() else {
        return Ok(None);
    };
    let Some(view) = branch.similarity_view() else {
        return Ok(None);
    };
    let equation = branch.topology().geometric_equation();
    let coefficient = |i: usize, j: usize| {
        equation
            .coefficients
            .get(i)
            .and_then(|row| row.get(j))
            .cloned()
            .unwrap_or_else(Real::zero)
    };
    for (i, row) in equation.coefficients.iter().enumerate() {
        for (j, value) in row.iter().enumerate() {
            if i + j > 2 && !value.definitely_zero() {
                return Ok(None);
            }
        }
    }
    let quadratic = coefficient(2, 0);
    if quadratic.definitely_zero()
        || !(&quadratic - &coefficient(0, 2)).definitely_zero()
        || !coefficient(1, 1).definitely_zero()
    {
        return Ok(None);
    }
    let two_a = &quadratic * Real::from(2);
    let center_x = (-coefficient(1, 0) / &two_a).map_err(GeometryError::Numeric)?;
    let center_y = (-coefficient(0, 1) / &two_a).map_err(GeometryError::Numeric)?;
    let center = match &view {
        None => CurvePoint2::new(center_x, center_y),
        Some(transform) => {
            let (a, b, d, e, x, y) = transform.affine_components();
            CurvePoint2::new(
                a * &center_x + b * &center_y + x,
                d * &center_x + e * &center_y + y,
            )
        }
    };
    let certify = |point: hypercurve::CurvePoint2| -> GeometryResult<Option<CurvePoint2>> {
        Ok(match point.coordinates() {
            Some(point) => Some(point.clone()),
            None => super::certified_branch_point(&point, branch)?,
        })
    };
    let domain = curve.parameter_domain();
    let (Some(lower), Some(upper)) = (domain.start().scalar(), domain.end().scalar()) else {
        return Ok(None);
    };
    let middle = ((lower + upper) / Real::from(2)).map_err(GeometryError::Numeric)?;
    let (Some(start), Some(mid), Some(end)) = (
        certify(curve.start())?,
        certify(
            curve
                .point_at(&middle.into())
                .map_err(GeometryError::from)?,
        )?,
        certify(curve.end())?,
    ) else {
        return Ok(None);
    };
    // The arc through start, middle and end turns like that triangle.
    let turn =
        (mid.x() - start.x()) * (end.y() - mid.y()) - (mid.y() - start.y()) * (end.x() - mid.x());
    let clockwise = match decided_order(compare_reals(
        &turn,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Greater => false,
        Ordering::Less => true,
        Ordering::Equal => return Ok(None),
    };
    Ok(hypercurve::CircularArc2::try_from_center(start, end, center, clockwise).ok())
}

/// Recover the preimage used to integrate an affine circle or polynomial
/// graph. Prefer stored scalar coordinates, otherwise certify them against
/// the unmapped equation. Propagate failures of either source query.
fn graph_source_coordinates(
    point: hypercurve::CurvePoint2,
    equation: &BivariatePolynomial,
) -> GeometryResult<Option<CurvePoint2>> {
    let base = super::planar_image::branch_source_point(point)?;
    match base.coordinates() {
        Some(point) => Ok(Some(point.clone())),
        None => super::certified_scalar_point(&base, equation),
    }
}

/// The source-chart circular arc of a curve that is a polynomial branch of a
/// circle with certified source endpoints, with the branch's exact affine
/// view `[a, b, d, e, x, y]` carrying that chart to the curve's own; `None`
/// otherwise. Used for measurement only.
pub(crate) fn source_circular_arc(
    curve: &Curve2,
) -> GeometryResult<Option<(hypercurve::CircularArc2, [Real; 6])>> {
    let original = curve
        .source_restriction()
        .map_or(curve, |(original, _, _)| original);
    let Some(branch) = original.polynomial_branch() else {
        return Ok(None);
    };
    let Some(view) = branch.affine_view() else {
        return Ok(None);
    };
    let equation = branch.topology().geometric_equation();
    let Some((center_x, center_y)) = circle_center(equation)? else {
        return Ok(None);
    };
    let source = |point| graph_source_coordinates(point, equation);
    let domain = curve.parameter_domain();
    let (Some(lower), Some(upper)) = (domain.start().scalar(), domain.end().scalar()) else {
        return Ok(None);
    };
    let middle = ((lower + upper) / Real::from(2)).map_err(GeometryError::Numeric)?;
    let (Some(start), Some(mid), Some(end)) = (
        source(curve.start())?,
        source(
            curve
                .point_at(&middle.into())
                .map_err(GeometryError::from)?,
        )?,
        source(curve.end())?,
    ) else {
        return Ok(None);
    };
    let turn =
        (mid.x() - start.x()) * (end.y() - mid.y()) - (mid.y() - start.y()) * (end.x() - mid.x());
    let clockwise = match decided_order(compare_reals(
        &turn,
        &Real::zero(),
        crate::STRICT_PREDICATES,
    ))? {
        Ordering::Greater => false,
        Ordering::Less => true,
        Ordering::Equal => return Ok(None),
    };
    Ok(hypercurve::CircularArc2::try_from_center(
        start,
        end,
        CurvePoint2::new(center_x, center_y),
        clockwise,
    )
    .ok()
    .map(|arc| (arc, view)))
}

/// The center of `A(x² + y²) + Dx + Ey + F = 0`, or `None` for other curves.
fn circle_center(equation: &BivariatePolynomial) -> GeometryResult<Option<(Real, Real)>> {
    let coefficient = |i: usize, j: usize| {
        equation
            .coefficients
            .get(i)
            .and_then(|row| row.get(j))
            .cloned()
            .unwrap_or_else(Real::zero)
    };
    for (i, row) in equation.coefficients.iter().enumerate() {
        for (j, value) in row.iter().enumerate() {
            if i + j > 2 && !value.definitely_zero() {
                return Ok(None);
            }
        }
    }
    let quadratic = coefficient(2, 0);
    if quadratic.definitely_zero()
        || !(&quadratic - &coefficient(0, 2)).definitely_zero()
        || !coefficient(1, 1).definitely_zero()
    {
        return Ok(None);
    }
    let two_a = &quadratic * Real::from(2);
    Ok(Some((
        (-coefficient(1, 0) / &two_a).map_err(GeometryError::Numeric)?,
        (-coefficient(0, 1) / &two_a).map_err(GeometryError::Numeric)?,
    )))
}

/// The image of a polynomial-graph branch `c y + G(x) = 0` (or
/// `c x + G(y) = 0`) with constant `c`, carried through its exact affine
/// view, as polynomial coordinates in the source graph parameter between the
/// certified source parameters of the curve's ends; `None` otherwise.
pub(crate) fn polynomial_graph_piece(curve: &Curve2) -> GeometryResult<Option<GraphPiece>> {
    let original = curve
        .source_restriction()
        .map_or(curve, |(original, _, _)| original);
    let Some(branch) = original.polynomial_branch() else {
        return Ok(None);
    };
    let Some([a, b, d, e, x, y]) = branch.affine_view() else {
        return Ok(None);
    };
    let equation = branch.topology().geometric_equation();
    let coefficient = |i: usize, j: usize| {
        equation
            .coefficients
            .get(i)
            .and_then(|row| row.get(j))
            .cloned()
            .unwrap_or_else(Real::zero)
    };
    // y as a polynomial in x when F = c y + G(x); else x in y.
    let graph_in = |first: bool| -> GeometryResult<Option<Vec<Real>>> {
        let linear = if first {
            coefficient(0, 1)
        } else {
            coefficient(1, 0)
        };
        if linear.definitely_zero() {
            return Ok(None);
        }
        let mut graph = Vec::new();
        for (i, row) in equation.coefficients.iter().enumerate() {
            for (j, value) in row.iter().enumerate() {
                let (along, across) = if first { (i, j) } else { (j, i) };
                if value.definitely_zero() || (across == 1 && along == 0) {
                    continue;
                }
                if across != 0 {
                    return Ok(None);
                }
                if graph.len() <= along {
                    let zero = Real::zero();
                    while graph.len() <= along {
                        push_geometry(&mut graph, zero.clone())?;
                    }
                }
                graph[along] = (-value.clone() / &linear).map_err(GeometryError::Numeric)?;
            }
        }
        Ok(Some(graph))
    };
    let (first_graph, graph) = match graph_in(true)? {
        Some(graph) => (true, graph),
        None => match graph_in(false)? {
            Some(graph) => (false, graph),
            None => return Ok(None),
        },
    };
    let source_parameter = |point: hypercurve::CurvePoint2| -> GeometryResult<Option<Real>> {
        let point = graph_source_coordinates(point, equation)?;
        Ok(point.map(|point| {
            if first_graph {
                point.x().clone()
            } else {
                point.y().clone()
            }
        }))
    };
    let (Some(t0), Some(t1)) = (
        source_parameter(curve.start())?,
        source_parameter(curve.end())?,
    ) else {
        return Ok(None);
    };
    // Source point (t, g(t)) or (g(t), t), then the affine view.
    let identity = geometry_vec([Real::zero(), Real::one()])?;
    let (sx, sy) = if first_graph {
        (identity, graph)
    } else {
        (graph, identity)
    };
    let combine = |p: &Real, q: &Real, offset: &Real| {
        let length = sx.len().max(sy.len()).max(1);
        geometry_table((0..length).map(|k| {
            let term = |poly: &Vec<Real>, factor: &Real| {
                poly.get(k)
                    .map_or_else(Real::zero, |value| value.clone() * factor)
            };
            let base = if k == 0 { offset.clone() } else { Real::zero() };
            base + term(&sx, p) + term(&sy, q)
        }))
    };
    Ok(Some(GraphPiece {
        u: combine(&a, &b, &x)?,
        v: combine(&d, &e, &y)?,
        t0,
        t1,
    }))
}

/// Integrate `h(start + s (end - start))` for `0 ≤ s ≤ 1`. The caller
/// supplies the signed coordinate differential for the boundary integral.
/// A refused power list or convolution aborts before returning a sum.
fn line_integral(
    h: &BivariatePolynomial,
    start: &CurvePoint2,
    end: &CurvePoint2,
) -> GeometryResult<Real> {
    let du = end.x() - start.x();
    let dv = end.y() - start.y();
    let u_line = [start.x().clone(), du];
    let v_line = [start.y().clone(), dv];
    let powers = |line: &[Real], count: usize| -> GeometryResult<_> {
        let mut powers = reserved_geometry_buffer(count)?;
        powers.push(geometry_vec([Real::one()])?);
        for i in 1..count {
            let next = univariate_product(&powers[i - 1], line)?;
            powers.push(next);
        }
        Ok(powers)
    };
    let rows = h.coefficients.len();
    let columns = h.coefficients.iter().map(Vec::len).max().unwrap_or(0);
    let u_powers = powers(&u_line, rows.max(1))?;
    let v_powers = powers(&v_line, columns.max(1))?;
    let mut total = Real::zero();
    for (i, row) in h.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            let term = univariate_product(&u_powers[i], &v_powers[j])?;
            for (k, value) in term.iter().enumerate() {
                total += (coefficient * value / Real::from((k + 1) as i64))
                    .map_err(GeometryError::Numeric)?;
            }
        }
    }
    Ok(total)
}

impl Surface {
    /// Exact volume of a certified tensor-graph solid whose top face is this
    /// polynomial tensor (all weights equal) trimmed by oriented UV loops
    /// of lines, circular arcs or polynomial graph pieces. The volume is `|det(u, v, d)|` times the
    /// integral over the trimmed UV region of `c |d(a, b)/d(u, v)|`; with
    /// constant weight `w0`, `c = C / (det w0)` and the Jacobian is `J / (det w0)^2`, where
    /// `J = A_u B_v - A_v B_u`. Green's theorem gives
    /// `integral C J = -sum integral H du` with `H` the v-antiderivative of
    /// `C J`; the integrand has one sign (positive heights, injective
    /// projection), so the volume is the absolute value. `None` for rational
    /// tensors with unequal weights or when a boundary integral declines.
    pub(crate) fn tensor_graph_volume(
        &self,
        frame: (&Point3, &Vector3, &Vector3, &Vector3),
        loops: &[Vec<GraphTrim>],
    ) -> GeometryResult<Option<Real>> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return Ok(None);
        };
        let first_weight = patch.weights[0][0].clone();
        for row in &patch.weights {
            for weight in row {
                if decided_order(compare_reals(
                    weight,
                    &first_weight,
                    crate::STRICT_PREDICATES,
                ))? != Ordering::Equal
                {
                    return Ok(None);
                }
            }
        }
        let (origin, u, v, d) = frame;
        let pullbacks = frame_pullbacks(patch, origin, u, v, d)?;
        use hypersolve::bivariate_arithmetic::bivariate_multiply;
        let c = &pullbacks.coordinates[2];
        let jacobian = pullbacks.projection_jacobian();
        let integrand = bivariate_multiply(c, &jacobian);
        let Some(signed) = green_boundary_integral(&integrand, loops)? else {
            return Ok(None);
        };
        // The integral is over frame coordinates (a, b, c); physical volume
        // carries the frame's |det(u, v, d)|.
        let scale = &pullbacks.determinant * &first_weight;
        let cube = (&scale * &scale * &scale).abs();
        let parameter_volume = (signed.abs() / cube).map_err(GeometryError::Numeric)?;
        Ok(Some(pullbacks.determinant.clone().abs() * parameter_volume))
    }

    /// The exact area of a flat tensor face: equal weights, coplanar
    /// controls and a plane Jacobian certified of one sign on the whole patch,
    /// so the area integral of |J| is |integral J| over the trims (Green's
    /// theorem), carried by the plane frame's area element.
    /// A proven degenerate control net has no frame. An unresolved
    /// squared length cannot establish a direction or plane normal.
    pub(crate) fn planar_tensor_area(
        &self,
        loops: &[Vec<GraphTrim>],
    ) -> GeometryResult<Option<Real>> {
        let SurfaceGeometry::RationalBezier(patch) = &self.data.geometry else {
            return Ok(None);
        };
        let first_weight = patch.weights[0][0].clone();
        let equal = |a: &Real, b: &Real| -> GeometryResult<bool> {
            Ok(decided_order(compare_reals(a, b, crate::STRICT_PREDICATES))? == Ordering::Equal)
        };
        for row in &patch.weights {
            for weight in row {
                if !equal(weight, &first_weight)? {
                    return Ok(None);
                }
            }
        }
        let origin = &patch.control_points[0][0];
        let zero = Real::zero();
        let direction = |axis: Option<&Vector3>| -> GeometryResult<Option<Vector3>> {
            for point in patch.control_points.iter().flatten() {
                let offset = point - origin;
                let vector = match axis {
                    None => offset,
                    Some(axis) => axis.cross(&offset),
                };
                if !equal(&vector.norm_squared(), &zero)? {
                    return Ok(Some(vector));
                }
            }
            Ok(None)
        };
        let Some(first) = direction(None)? else {
            return Ok(None);
        };
        let Some(normal) = direction(Some(&first))? else {
            return Ok(None);
        };
        for point in patch.control_points.iter().flatten() {
            if !equal(&(point - origin).dot(&normal), &zero)? {
                return Ok(None);
            }
        }
        let u = first;
        let v = normal.cross(&u);
        let pullbacks = frame_pullbacks(patch, origin, &u, &v, &normal)?;
        let jacobian = pullbacks.projection_jacobian();
        // Surface area integrates |J|; a Jacobian of one certified sign on
        // the whole patch makes that |integral J|.
        let negated = bivariate_scale(copy_pullback(&jacobian)?, &-Real::one());
        if !positive_on_unit_square(&jacobian)? && !positive_on_unit_square(&negated)? {
            return Ok(None);
        }
        let Some(signed) = green_boundary_integral(&jacobian, loops)? else {
            return Ok(None);
        };
        let scale = &pullbacks.determinant * &first_weight;
        let parameter_area = (signed.abs() / (&scale * &scale)).map_err(GeometryError::Numeric)?;
        let cell = u
            .cross(&v)
            .norm_squared()
            .sqrt()
            .map_err(GeometryError::Numeric)?;
        Ok(Some(parameter_area * cell))
    }
}

/// `integral integral integrand du dv` over the region bounded by the
/// oriented trims, by Green's theorem with H(u, v) = integral_0^v integrand.
/// Unsupported sweeps decline the integral. Discard partial sums if
/// constructing H or integrating any trim fails.
fn green_boundary_integral(
    integrand: &BivariatePolynomial,
    loops: &[Vec<GraphTrim>],
) -> GeometryResult<Option<Real>> {
    let antiderivative =
        BivariatePolynomial::new(collect_geometry(integrand.coefficients.iter().map(
            |row| {
                collect_geometry(std::iter::once(Ok(Real::zero())).chain(
                    row.iter().enumerate().map(|(j, value)| {
                        (value / Real::from((j + 1) as i64)).map_err(GeometryError::Numeric)
                    }),
                ))
            },
        ))?);
    let mut signed = Real::zero();
    for boundary in loops {
        for segment in boundary {
            match segment {
                GraphTrim::Line(start, end) => {
                    let du = end.x() - start.x();
                    signed -= du * line_integral(&antiderivative, start, end)?;
                }
                GraphTrim::Arc(arc) => {
                    let Some(value) = arc_u_integral(&antiderivative, arc)? else {
                        return Ok(None);
                    };
                    signed -= value;
                }
                GraphTrim::Graph(piece) => {
                    signed -= piece.integral(&antiderivative, Axis2::X)?;
                }
            }
        }
    }
    Ok(Some(signed))
}

#[cfg(test)]
/// Tensor graph certificates, oriented integrals and recovery after
/// denied geometry work or storage.
mod tests {
    use super::*;

    /// Unit-weight biquadratic patch covering `z = x² + y²` on `[-1, 1]²`.
    fn paraboloid() -> Surface {
        let xs = [-1, 0, 1];
        let a = [1, -1, 1];
        Surface::rational_bezier(
            (0..3)
                .map(|i| {
                    (0..3)
                        .map(|j| Point3::new(xs[j].into(), xs[i].into(), (a[i] + a[j]).into()))
                        .collect()
                })
                .collect(),
            vec![vec![Real::one(); 3]; 3],
        )
        .unwrap()
    }

    /// Refusing topology work while proving the height positive must preserve
    /// the solver's failure inside the operation. The same surface can retry.
    #[test]
    fn graph_height_certificate_preserves_work_exhaustion() {
        let surface = paraboloid();
        let below = Point3::new(0.into(), 0.into(), (-1).into());
        let certify =
            || surface.certify_tensor_graph(&below, &Vector3::x(), &Vector3::y(), &Vector3::z());
        let mut observed = None;
        let denied = crate::OperationContext::strict(crate::WorkBudget::ZERO)
            .evaluate(|| observed = Some(certify()));
        assert_eq!(denied.result.unwrap_err().limit(), 0);
        assert_eq!(
            observed,
            Some(Err(GeometryError::PolynomialTopology(
                hypersolve::bivariate_topology::BivariateTopologyError::BudgetExhausted
            )))
        );
        assert_eq!(certify(), Ok(true));
    }

    /// z = x^2 + y^2 is a graph strictly above z = -1 although its middle
    /// control point (0, 0, -2) lies below; it dips below z = 1/2.
    #[test]
    fn graph_certificate_is_exact_beyond_the_control_hull() {
        let surface = paraboloid();
        let (u, v, d) = (Vector3::y(), Vector3::x(), Vector3::z());
        let below = Point3::new(0.into(), 0.into(), (-1).into());
        assert!(surface.certify_tensor_graph(&below, &u, &v, &d).unwrap());
        let crossing = Point3::new(0.into(), 0.into(), (Real::one() / Real::from(2)).unwrap());
        assert!(!surface.certify_tensor_graph(&crossing, &u, &v, &d).unwrap());
    }

    use crate::reservation::{with_refused_layout, with_refused_reservation};

    /// Positive unit quadrant sweep. Reversing both traversal and endpoints
    /// changes the sign of every moment on the same selected quarter.
    fn quadrant(reverse: bool) -> CircularArc2 {
        let p = CurvePoint2::from_values;
        let (a, b) = (p(1, 0), p(0, 1));
        let (start, end) = if reverse { (b, a) } else { (a, b) };
        CircularArc2::try_from_center(start, end, p(0, 0), reverse).unwrap()
    }

    /// Denied sweep construction must survive integration as the original
    /// planar failure. With H = v the signed arc integral is minus π/4.
    #[test]
    fn angular_sweep_refusals() {
        use crate::error::refusals::{Query, check};
        let h = BivariatePolynomial::new(vec![vec![0.into(), 1.into()]]);
        let arc = quadrant(false);
        let run = || arc_u_integral(&h, &arc);
        check(Query::Sweep, run, |error| error);
        assert_eq!(run(), Ok(Some((-Real::pi() / Real::from(4)).unwrap())));
    }

    /// On the quarter circle the integrals of u, uv³, u²v and u³
    /// against du are −1/2, −1/5, −π/16 and −1/4. A missing constant
    /// row and shorter later rows exercise both moment reductions.
    #[test]
    fn ragged_angular_moments_retry() {
        let h = BivariatePolynomial::new(vec![
            vec![],
            vec![1.into(), 0.into(), 0.into(), 1.into()],
            vec![0.into(), 1.into()],
            vec![1.into()],
        ]);
        let refused = Err(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        for reverse in [false, true] {
            let arc = quadrant(reverse);
            let run = || arc_u_integral(&h, &arc);
            assert_eq!(with_refused_reservation::<Vec<Real>, _>(0, run), refused);
            assert_eq!(with_refused_layout::<Real, _>(Some(4), 1, run), refused);
            let magnitude =
                (Real::from(19) / Real::from(20)).unwrap() + (Real::pi() / Real::from(16)).unwrap();
            assert_eq!(
                run(),
                Ok(Some(if reverse { magnitude } else { -magnitude }))
            );
        }
    }

    /// The diagonal (0,0) → (1,1) has ∫(u² + uv) ds = 2/3 for the
    /// unit interpolation parameter s. Refuse both a power list and
    /// a quadratic coefficient product before retrying.
    #[test]
    fn line_powers_retry() {
        let h = BivariatePolynomial::new(vec![vec![], vec![0.into(), 1.into()], vec![1.into()]]);
        let p = CurvePoint2::from_values;
        let run = || line_integral(&h, &p(0, 0), &p(1, 1));
        let refused = Err(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        assert_eq!(with_refused_reservation::<Vec<Real>, _>(1, run), refused);
        assert_eq!(with_refused_layout::<Real, _>(Some(3), 0, run), refused);
        assert_eq!(
            run(),
            (Real::from(2) / Real::from(3)).map_err(GeometryError::Numeric)
        );
    }

    /// Green's integral of one over the region between v = u² and
    /// the returning diagonal is 1/6. Reject a missing antiderivative
    /// row or product on the curved edge and retry the complete walk.
    #[test]
    fn polynomial_green_retry() {
        let p = CurvePoint2::from_values;
        let f = BivariatePolynomial::new(vec![vec![1.into()]]);
        let loops = [vec![
            GraphTrim::Graph(GraphPiece {
                u: vec![0.into(), 1.into()],
                v: vec![0.into(), 0.into(), 1.into()],
                t0: 0.into(),
                t1: 1.into(),
            }),
            GraphTrim::Line(p(1, 1), p(0, 0)),
        ]];
        let run = || green_boundary_integral(&f, &loops);
        let refused = Err(GeometryError::Numeric(hyperreal::Problem::Exhausted));
        assert_eq!(with_refused_reservation::<Vec<Real>, _>(0, run), refused);
        assert_eq!(with_refused_layout::<Real, _>(Some(2), 0, run), refused);
        assert_eq!(with_refused_layout::<Real, _>(Some(3), 0, run), refused);
        assert_eq!(run(), Ok(Some((Real::one() / Real::from(6)).unwrap())));
    }

    /// On (t², t³) for 0 ≤ t ≤ 2, integrating one gives 4 against
    /// du and 8 against dv. The derivative and final product have
    /// the same length. Both reservations must be fallible.
    #[test]
    fn graph_differential_retry() {
        let piece = GraphPiece {
            u: vec![0.into(), 0.into(), 1.into()],
            v: vec![0.into(), 0.into(), 0.into(), 1.into()],
            t0: 0.into(),
            t1: 2.into(),
        };
        let one = BivariatePolynomial::new(vec![vec![1.into()]]);
        for (axis, length, expected) in [(Axis2::X, 2, 4), (Axis2::Y, 3, 8)] {
            let run = || piece.integral(&one, axis);
            for skip in 0..2 {
                assert_eq!(
                    with_refused_layout::<Real, _>(Some(length), skip, run),
                    Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
                );
            }
            assert_eq!(run(), Ok(expected.into()));
        }
    }

    /// Recover a selected v = u² branch. Refusing either coordinate
    /// polynomial of the affine view leaves the source available for retry.
    #[test]
    fn graph_coordinate_retry() {
        let f = BivariatePolynomial::new(vec![vec![0.into(), (-1).into()], vec![], vec![1.into()]]);
        let zeros = implicit_tensor::unit_square_zeros(&f).unwrap();
        let run = || polynomial_graph_piece(&zeros.curves[0]);
        for skip in 0..2 {
            assert!(matches!(
                with_refused_layout::<Real, _>(Some(3), skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        let piece = run().unwrap().unwrap();
        assert_eq!(piece.u, [Real::zero(), Real::one(), Real::zero()]);
        assert_eq!(piece.v, [Real::zero(), Real::zero(), Real::one()]);
    }

    /// The first displacement is zero by angle addition. Its unresolved
    /// squared norm cannot serve as proof of a usable plane direction.
    #[test]
    fn planar_basis_requires_decided_norm() {
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        let norm = &zero * &zero;
        let error = decided_order(compare_reals(
            &norm,
            &Real::zero(),
            crate::STRICT_PREDICATES,
        ))
        .unwrap_err();
        let p = |x| Point3::new(x, 0.into(), 0.into());
        let surface = Surface::rational_bezier(
            vec![vec![p(0.into()), p(zero)], vec![p(1.into()), p(2.into())]],
            vec![vec![1.into(); 2]; 2],
        )
        .unwrap();
        assert_eq!(surface.planar_tensor_area(&[]), Err(error));
    }

    /// The paraboloid takes height one over its center in a frame
    /// based at z = −1. A refused pullback cannot imply exterior.
    #[test]
    fn height_order_retry() {
        let surface = paraboloid();
        let below = Point3::new(0.into(), 0.into(), (-1).into());
        let run = || {
            surface.tensor_graph_height_order(
                (&below, &Vector3::x(), &Vector3::y(), &Vector3::z()),
                &Real::zero(),
                &Real::zero(),
                &Real::one(),
            )
        };
        assert_eq!(
            with_refused_reservation::<Vec<Real>, _>(0, run),
            Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
        );
        assert_eq!(run(), Ok(Some(Ordering::Equal)));
    }
}
