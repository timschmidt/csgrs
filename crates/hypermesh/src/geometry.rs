//! Hyperreal planes, AABBs, and vector helpers.

use std::cmp::Ordering;

use hyperlattice::{
    HomogeneousPoint3, Matrix4, Plane3Coefficients, Point3, ProjectivePlane3, Rational, Real,
};

use crate::context::{DecisionContext, MeshCertainty, MeshContext, MeshOutcome};
use crate::error::{HypermeshError, HypermeshResult};
/// Sign of an oriented plane expression under the selected policy.
pub use crate::predicate::Classification;
/// Return the sign for this homogeneous representative, including zero weight.
pub use crate::predicate::classify_homogeneous_plane_form;
/// Classify an affine point relative to an oriented plane.
pub use crate::predicate::classify_point;
/// Compare scalar values under the mesh policy and return the decision receipt.
pub use crate::predicate::compare_real;
pub(crate) use crate::predicate::compare_real_decision;

/// Reject a zero squared norm using only the receipt of that sign test.
/// A terminal zero cannot justify division or establish degeneracy.
pub(crate) fn zero_normal_error(
    certainty: MeshCertainty,
    predicate: &'static str,
) -> HypermeshError {
    match certainty {
        MeshCertainty::Certified => HypermeshError::DegeneratePointSet,
        MeshCertainty::Approximate512Consumed => HypermeshError::PredicateUndecided {
            predicate,
            refinement: None,
        },
    }
}

/// Distinguish a proved point at infinity from the invalid all-zero tuple.
/// A terminal zero weight leaves finiteness undecided. At certified zero
/// weight any certified nonzero spatial component suffices, even if an
/// earlier one could not be classified.
pub(crate) fn zero_weight_error(
    point: &HomogeneousPoint3,
    certainty: MeshCertainty,
) -> HypermeshError {
    if certainty == MeshCertainty::Approximate512Consumed {
        return HypermeshError::PredicateUndecided {
            predicate: "nonzero homogeneous weight",
            refinement: None,
        };
    }
    let mut unresolved = None;
    for coordinate in [&point.x, &point.y, &point.z] {
        match hyperlimit::classify_real_sign(coordinate, hyperlimit::PredicatePolicy::STRICT) {
            hyperlimit::PredicateOutcome::Decided {
                value: hyperlimit::Sign::Zero,
                ..
            } => {}
            hyperlimit::PredicateOutcome::Decided { .. } => return HypermeshError::PointAtInfinity,
            hyperlimit::PredicateOutcome::Unknown { needed, stage } => {
                unresolved.get_or_insert(hyperlimit::PredicateRefinement { needed, stage });
            }
        }
    }
    if let Some(request) = unresolved {
        HypermeshError::PredicateUndecided {
            predicate: "nonzero homogeneous direction",
            refinement: Some(request),
        }
    } else {
        HypermeshError::InvalidHomogeneousPoint
    }
}

/// Divide xyz by the homogeneous scale. Unit scale shares the coordinates.
/// Rational weights retain native affine division. Symbolic weights use one
/// policy sign decision for all three coordinates. A zero weight requires a
/// separate validity check on the direction. Scalar construction errors
/// retain their source.
pub(crate) fn affine_projective_point_decision(
    decisions: &DecisionContext,
    point: &HomogeneousPoint3,
) -> HypermeshResult<Point3> {
    if point.w.definitely_one() {
        return Ok(Point3::new(
            point.x.clone(),
            point.y.clone(),
            point.z.clone(),
        ));
    }
    if let Some(weight) = point.w.exact_rational_ref() {
        if weight.is_zero() {
            return Err(zero_weight_error(point, MeshCertainty::Certified));
        }
        return point
            .to_affine_point()
            .map_err(HypermeshError::ProjectiveScalar);
    }
    let sign = decisions.with_local_receipt(|| {
        decisions.decide(
            hyperlimit::classify_real_sign(&point.w, decisions.policy()),
            "projective reciprocal",
        )
    })?;
    if sign.value == hyperlimit::Sign::Zero {
        return Err(zero_weight_error(point, sign.certainty));
    }
    let reciprocal = point
        .w
        .inverse_ref_assuming_nonzero()
        .map_err(HypermeshError::ProjectiveScalar)?;
    Ok(Point3::new(
        &point.x * &reciprocal,
        &point.y * &reciprocal,
        &point.z * reciprocal,
    ))
}

/// Coefficients of the oriented form `normal · point + offset`.
/// A nonzero normal defines a plane. Construction also admits constant
/// forms. Equality compares the stored expressions component by component,
/// so rescaling can change equality while preserving the zero set.
#[derive(Clone, Debug, PartialEq)]
pub struct Plane {
    /// Plane normal coefficients.
    pub normal: Point3,
    /// Constant offset.
    pub offset: Real,
}

impl Plane {
    /// Stores the oriented coefficients as supplied, including a zero normal.
    pub const fn new(normal: Point3, offset: Real) -> Self {
        Self { normal, offset }
    }

    /// Constructs a plane from scalar coefficients.
    pub fn from_coefficients(a: Real, b: Real, c: Real, d: Real) -> Self {
        Self::new(Point3::new(a, b, c), d)
    }

    /// Constructs an axis-aligned plane `point[axis] - value = 0`.
    ///
    /// # Panics
    ///
    /// Panics unless the axis is 0 (x), 1 (y) or 2 (z).
    pub fn axis_aligned(axis: usize, value: Real) -> Self {
        let zero = Real::zero();
        let one = Real::one();
        let normal = match axis {
            0 => Point3::new(one, zero.clone(), zero),
            1 => Point3::new(zero.clone(), one, zero),
            2 => Point3::new(zero.clone(), zero, one),
            _ => panic!("axis must be 0, 1, or 2"),
        };
        Self::new(normal, -value)
    }

    /// Axis whose coordinate this plane fixes exactly: the other two normal
    /// components are exact zeros and the remaining one and the offset are
    /// exact rationals. Other planes return `None`.
    fn exact_axis(&self) -> Option<usize> {
        let normal = [&self.normal.x, &self.normal.y, &self.normal.z]
            .map(|component| component.exact_rational_ref());
        let is_zero = |component: Option<&Rational>| component.is_some_and(Rational::is_zero);
        let axis = match normal.map(is_zero) {
            [false, true, true] => 0,
            [true, false, true] => 1,
            [true, true, false] => 2,
            _ => return None,
        };
        (normal[axis].is_some() && self.offset.exact_rational_ref().is_some()).then_some(axis)
    }

    /// Constructs the oriented plane with `normal` through `point`.
    ///
    /// Wide exact-dyadic normals are projective coordinates: one positive
    /// common scale has no geometric meaning. Remove it before constructing
    /// the offset so repeated predicates do not carry that scale into every
    /// product. General exact-rational and symbolic normals retain the usual
    /// `Real` expression path.
    pub(crate) fn from_normal_and_point(
        normal: Point3,
        point: &Point3,
        normalize_wide_dyadic: bool,
    ) -> Self {
        if normalize_wide_dyadic
            && let [Some(x), Some(y), Some(z)] =
                [&normal.x, &normal.y, &normal.z].map(Real::exact_rational_ref)
            && let [Some(px), Some(py), Some(pz)] =
                [&point.x, &point.y, &point.z].map(Real::exact_rational_ref)
            && [x, y, z, px, py, pz].into_iter().all(Rational::is_dyadic)
        {
            let [x, y, z] = Rational::primitive_integer_ratio([x, y, z]);
            let offset = Rational::signed_product_sum_known_dyadic(
                [false; 3],
                [[&x, px], [&y, py], [&z, pz]],
            );
            return Self::new(
                Point3::new(Real::from(x), Real::from(y), Real::from(z)),
                Real::from(offset),
            );
        }
        let offset = -dot_point(&normal, point);
        Self::new(normal, offset)
    }

    /// Returns the exact homogeneous reflection across this plane.
    ///
    /// For `n · x + d = 0`, reflection is
    /// `x' = x - 2 (n · x + d) n / (n · n)`. Keeping this operation beside
    /// Hypermesh's native plane prevents modeling layers from introducing a
    /// second plane carrier solely to mirror triangle geometry. A certified
    /// zero squared norm gives [`HypermeshError::DegeneratePointSet`]. An
    /// unresolved sign or terminal zero gives [`HypermeshError::PredicateUndecided`].
    /// Reciprocal construction retains the original scalar failure.
    pub fn reflection_matrix(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<Matrix4>> {
        let decisions = DecisionContext::new(context);
        let matrix = self.reflection_matrix_decision(&decisions)?;
        Ok(decisions.finish(matrix))
    }

    /// Assemble the affine reflection using a policy-decided reciprocal squared norm.
    pub(crate) fn reflection_matrix_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<Matrix4> {
        let nx = self.normal.x.clone();
        let ny = self.normal.y.clone();
        let nz = self.normal.z.clone();
        let squared_norm =
            nx.clone() * nx.clone() + ny.clone() * ny.clone() + nz.clone() * nz.clone();
        let predicate = "plane normal nonzero";
        let sign = decisions.with_local_receipt(|| {
            decisions.decide(
                hyperlimit::classify_real_sign(&squared_norm, decisions.policy()),
                predicate,
            )
        })?;
        match sign.value {
            hyperlimit::Sign::Zero => return Err(zero_normal_error(sign.certainty, predicate)),
            hyperlimit::Sign::Negative => return Err(HypermeshError::UnknownClassification),
            hyperlimit::Sign::Positive => {}
        }
        let reciprocal = squared_norm
            .inverse_ref_assuming_nonzero()
            .map_err(|source| HypermeshError::Scalar {
                operation: "plane reflection",
                source,
            })?;
        let factor = Real::from(2_u8) * reciprocal;
        let one = Real::one();
        let zero = Real::zero();
        Ok(Matrix4::from_row_major([
            one.clone() - factor.clone() * nx.clone() * nx.clone(),
            -factor.clone() * nx.clone() * ny.clone(),
            -factor.clone() * nx.clone() * nz.clone(),
            -factor.clone() * self.offset.clone() * nx.clone(),
            -factor.clone() * ny.clone() * nx.clone(),
            one.clone() - factor.clone() * ny.clone() * ny.clone(),
            -factor.clone() * ny.clone() * nz.clone(),
            -factor.clone() * self.offset.clone() * ny.clone(),
            -factor.clone() * nz.clone() * nx,
            -factor.clone() * nz.clone() * ny,
            one - factor.clone() * nz.clone() * nz.clone(),
            -factor * self.offset.clone() * nz,
            zero.clone(),
            zero.clone(),
            zero,
            Real::one(),
        ]))
    }

    /// Orient the plane by `(p1 - p0) × (p2 - p0)`. Collinear points
    /// yield a mathematically zero normal, which can still require a
    /// predicate to recognize. Wide dyadic inputs can lose a positive
    /// common scale, so the normal need not have the cross product's length.
    pub fn from_points(p0: &Point3, p1: &Point3, p2: &Point3) -> Self {
        if let [
            Some(x0),
            Some(y0),
            Some(z0),
            Some(x1),
            Some(y1),
            Some(z1),
            Some(x2),
            Some(y2),
            Some(z2),
        ] = [
            &p0.x, &p0.y, &p0.z, &p1.x, &p1.y, &p1.z, &p2.x, &p2.y, &p2.z,
        ]
        .map(Real::exact_rational_ref)
        {
            if let Some([x, y, z, offset]) = Rational::affine_plane3_coefficients_known_dyadic([
                [x0, y0, z0],
                [x1, y1, z1],
                [x2, y2, z2],
            ]) {
                return Self::new(
                    Point3::new(Real::from(x), Real::from(y), Real::from(z)),
                    Real::from(offset),
                );
            }
            let exact_dyadic = [x0, y0, z0, x1, y1, z1, x2, y2, z2]
                .into_iter()
                .all(Rational::is_dyadic);
            let signs = [true, false, false, false, true, true];
            let x_terms = [[y1, z2], [y1, z0], [y0, z2], [z1, y2], [z1, y0], [z0, y2]];
            let y_terms = [[z1, x2], [z1, x0], [z0, x2], [x1, z2], [x1, z0], [x0, z2]];
            let z_terms = [[x1, y2], [x1, y0], [x0, y2], [y1, x2], [y1, x0], [y0, x2]];
            let x = if exact_dyadic {
                Rational::signed_product_sum_known_dyadic(signs, x_terms)
            } else {
                Rational::signed_product_sum(signs, x_terms)
            };
            let y = if exact_dyadic {
                Rational::signed_product_sum_known_dyadic(signs, y_terms)
            } else {
                Rational::signed_product_sum(signs, y_terms)
            };
            let z = if exact_dyadic {
                Rational::signed_product_sum_known_dyadic(signs, z_terms)
            } else {
                Rational::signed_product_sum(signs, z_terms)
            };
            let [x, y, z] = if exact_dyadic {
                // The fixed-stack constructor above already handles narrow
                // dyadics. Once it declines, remove the cross product's
                // positive projective scale before forming the offset so that
                // later predicates never multiply that dead factor again.
                Rational::primitive_integer_ratio([&x, &y, &z])
            } else {
                [x, y, z]
            };
            let offset_terms = [[&x, x0], [&y, y0], [&z, z0]];
            let offset = if exact_dyadic {
                Rational::signed_product_sum_known_dyadic([false; 3], offset_terms)
            } else {
                Rational::signed_product_sum([false; 3], offset_terms)
            };
            return Self::new(
                Point3::new(Real::from(x), Real::from(y), Real::from(z)),
                Real::from(offset),
            );
        }
        let u = sub_points(p1, p0);
        let v = sub_points(p2, p0);
        let normal = cross_arrays(&u, &v);
        let offset = -dot_point(&normal, p0);
        Self::new(normal, offset)
    }

    /// Returns whether three affine points define a valid plane under the
    /// configured predicate policy. A terminal decision qualifies the result.
    ///
    /// This is the allocation-reduced validation counterpart of
    /// `Plane::from_points(...).is_valid()`: it classifies triangle
    /// degeneracy through Hyperlimit without constructing a plane offset.
    /// Unresolved degeneracy returns a predicate error.
    #[inline]
    pub fn points_are_nondegenerate(
        context: &MeshContext,
        p0: &Point3,
        p1: &Point3,
        p2: &Point3,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let nondegenerate = Self::decide_points_are_nondegenerate(&decisions, p0, p1, p2)?;
        Ok(decisions.finish(nondegenerate))
    }

    /// Decides whether three affine points define a valid plane, preserving
    /// predicate uncertainty for geometry-producing callers.
    #[inline]
    pub(crate) fn decide_points_are_nondegenerate(
        decisions: &DecisionContext,
        p0: &Point3,
        p1: &Point3,
        p2: &Point3,
    ) -> crate::error::HypermeshResult<bool> {
        decisions
            .decide(
                hyperlimit::classify_triangle3_degeneracy(p0, p1, p2, decisions.policy()),
                "3D triangle degeneracy",
            )
            .map(|degeneracy| matches!(degeneracy, hyperlimit::TriangleDegeneracy::NonDegenerate))
    }

    /// For three points known to lie on this plane, use a rational projection
    /// along a nonzero normal component or classify the original 3D triangle.
    pub(crate) fn points_are_collinear_on_support(
        &self,
        decisions: &DecisionContext,
        a: &Point3,
        b: &Point3,
        c: &Point3,
    ) -> crate::error::HypermeshResult<bool> {
        let normal = [&self.normal.x, &self.normal.y, &self.normal.z];
        let coordinates = [[&a.x, &a.y, &a.z], [&b.x, &b.y, &b.z], [&c.x, &c.y, &c.z]];
        for (axis, coefficient) in normal.into_iter().enumerate() {
            let Some(component) = coefficient.exact_rational_ref() else {
                continue;
            };
            if component.is_zero() {
                continue;
            }
            let u = (axis + 1) % 3;
            let v = (axis + 2) % 3;
            let [Some(au), Some(bu), Some(cu)] =
                coordinates.map(|point| point[u].exact_rational_ref())
            else {
                break;
            };
            let [Some(av), Some(bv), Some(cv)] =
                coordinates.map(|point| point[v].exact_rational_ref())
            else {
                break;
            };
            if (au == bu && bu == cu) || (av == bv && bv == cv) {
                return Ok(true);
            }
            return Ok(Rational::signed_product_sum_ordering(
                [true, true, true, false, false, false],
                [[au, bv], [bu, cv], [cu, av], [au, cv], [bu, av], [cu, bv]],
            ) == std::cmp::Ordering::Equal);
        }
        Ok(!Self::decide_points_are_nondegenerate(decisions, a, b, c)?)
    }

    /// Returns this plane with all coefficients negated.
    pub fn inverted(&self) -> Self {
        Self::new(
            Point3::new(
                -self.normal.x.clone(),
                -self.normal.y.clone(),
                -self.normal.z.clone(),
            ),
            -self.offset.clone(),
        )
    }

    /// Returns the exact expression `normal . point + offset`.
    pub fn expression_at_point(&self, point: &Point3) -> Real {
        Real::signed_product_sum(
            [true, true, true, true],
            [
                [&self.normal.x, &point.x],
                [&self.normal.y, &point.y],
                [&self.normal.z, &point.z],
                [&self.offset, &Real::one()],
            ],
        )
    }

    /// Returns true when the policy finds a nonzero component. A later
    /// nonzero component can settle validity after an unresolved one.
    pub fn is_valid(&self, context: &MeshContext) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        let valid = self.decide_is_valid(&decisions)?;
        Ok(decisions.finish(valid))
    }

    /// Retain the first unresolved component request unless another component
    /// proves the normal nonzero.
    #[inline]
    pub(crate) fn decide_is_valid(
        &self,
        decisions: &DecisionContext,
    ) -> crate::error::HypermeshResult<bool> {
        let mut unresolved = None;
        for component in [&self.normal.x, &self.normal.y, &self.normal.z] {
            match crate::predicate::classify_real(decisions, component) {
                Ok(Classification::Negative | Classification::Positive) => return Ok(true),
                Ok(Classification::On) => {}
                Err(crate::error::HypermeshError::PredicateUndecided { refinement, .. }) => {
                    unresolved.get_or_insert(refinement);
                }
                Err(error) => return Err(error),
            }
        }
        if let Some(refinement) = unresolved {
            Err(crate::error::HypermeshError::PredicateUndecided {
                predicate: "plane normal nonzero",
                refinement,
            })
        } else {
            Ok(false)
        }
    }

    /// Converts to hyperlattice's projective plane carrier.
    pub fn as_projective(&self) -> ProjectivePlane3 {
        ProjectivePlane3::new(self.normal.clone(), self.offset.clone())
    }

    /// Return the unique axis and split coordinate when exactly one
    /// component of the normal is nonzero under the selected policy.
    ///
    /// A zero normal or two nonzero components give `None`. An unresolved
    /// sign needed to distinguish these cases from an axial plane returns
    /// [`HypermeshError::PredicateUndecided`]. A terminal zero can qualify
    /// either outcome. In that case the returned axis, if any, describes
    /// the policy decision and does not certify exact axis alignment.
    /// The split is `-offset / normal[axis]`. Division failure retains
    /// the scalar error in [`HypermeshError::Scalar`].
    pub fn axis_split_value(
        &self,
        context: &MeshContext,
    ) -> HypermeshResult<MeshOutcome<Option<(usize, Real)>>> {
        let decisions = DecisionContext::new(context);
        let mut candidate = None;
        let mut unresolved = None;
        for (axis, component) in [&self.normal.x, &self.normal.y, &self.normal.z]
            .into_iter()
            .enumerate()
        {
            if component.definitely_zero() {
                continue;
            }
            match crate::predicate::classify_real(&decisions, component) {
                Ok(Classification::On) => {}
                Ok(Classification::Negative | Classification::Positive) => {
                    if candidate.is_some() {
                        return Ok(decisions.finish(None));
                    }
                    candidate = Some((axis, component));
                }
                Err(error @ HypermeshError::PredicateUndecided { .. }) => {
                    unresolved.get_or_insert(error);
                }
                Err(error) => return Err(error),
            }
        }
        if let Some(error) = unresolved {
            return Err(error);
        }
        let Some((axis, component)) = candidate else {
            return Ok(decisions.finish(None));
        };
        let quotient = (&self.offset / component).map_err(|source| HypermeshError::Scalar {
            operation: "plane axis split",
            source,
        })?;
        Ok(decisions.finish(Some((axis, -quotient))))
    }
}

impl Plane3Coefficients for Plane {
    /// Borrow the three oriented coefficients for a Hyperlattice predicate.
    fn normal(&self) -> &Point3 {
        &self.normal
    }

    /// Borrow the constant term in the same scale as the normal.
    fn offset(&self) -> &Real {
        &self.offset
    }
}

/// Endpoints of a closed axis-aligned box. Equal endpoints on an axis are valid.
/// Policy-bearing operations check the current endpoints before using the box.
#[derive(Clone, Debug, PartialEq)]
pub struct Aabb {
    /// Minimum coordinate.
    pub min: Point3,
    /// Maximum coordinate.
    pub max: Point3,
}

impl Aabb {
    /// Stores the supplied endpoints in order without comparing them.
    pub const fn new(min: Point3, max: Point3) -> Self {
        Self { min, max }
    }

    /// Returns the signed difference between upper and lower coordinates.
    /// Panics for an axis outside 0..3.
    pub fn extent(&self, axis: usize) -> Real {
        axis_ref(&self.max, axis) - axis_ref(&self.min, axis)
    }

    /// Selects the largest extent, preferring x, then y, then z on ties.
    /// Endpoint and extent comparisons contribute to the returned certainty.
    /// Inverted bounds or an unresolved required comparison return an error.
    pub fn longest_axis(&self, context: &MeshContext) -> HypermeshResult<MeshOutcome<usize>> {
        let decisions = DecisionContext::new(context);
        validate_bounds_order(&decisions, [(&self.min, &self.max)])?;
        let axis = self.longest_axis_decision(&decisions)?;
        Ok(decisions.finish(axis))
    }

    /// Compare extents of an admitted box within the enclosing receipt.
    pub(crate) fn longest_axis_decision(
        &self,
        decisions: &DecisionContext,
    ) -> HypermeshResult<usize> {
        let ex = self.extent(0);
        let ey = self.extent(1);
        let ez = self.extent(2);
        if compare_real_decision(decisions, &ex, &ey)? != Ordering::Less
            && compare_real_decision(decisions, &ex, &ez)? != Ordering::Less
        {
            Ok(0)
        } else if compare_real_decision(decisions, &ey, &ez)? != Ordering::Less {
            Ok(1)
        } else {
            Ok(2)
        }
    }

    /// Averages the two coordinates on the given axis. Panics for an axis outside 0..3.
    pub fn midpoint(&self, axis: usize) -> Real {
        ((axis_ref(&self.min, axis) + axis_ref(&self.max, axis)) / Real::from(2))
            .expect("division by literal two is always valid")
    }

    /// Constructs a positive-axis plane at the midpoint. Panics for an axis outside 0..3.
    pub fn splitting_plane(&self, axis: usize) -> Plane {
        Plane::axis_aligned(axis, self.midpoint(axis))
    }

    /// Includes points on the boundary. Checks endpoint order before testing
    /// membership, including when an earlier axis alone would exclude the point.
    pub fn contains_point(
        &self,
        context: &MeshContext,
        point: &Point3,
    ) -> HypermeshResult<MeshOutcome<bool>> {
        let decisions = DecisionContext::new(context);
        validate_bounds_order(&decisions, [(&self.min, &self.max)])?;
        let contains = self.contains_point_decision(&decisions, point)?;
        Ok(decisions.finish(contains))
    }

    /// Test lower and upper bounds on each axis of an admitted box.
    pub(crate) fn contains_point_decision(
        &self,
        decisions: &DecisionContext,
        point: &Point3,
    ) -> HypermeshResult<bool> {
        for axis in 0..3 {
            if compare_real_decision(decisions, axis_ref(point, axis), axis_ref(&self.min, axis))?
                .is_lt()
                || compare_real_decision(
                    decisions,
                    axis_ref(point, axis),
                    axis_ref(&self.max, axis),
                )?
                .is_gt()
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Replaces the upper coordinate with `value`. A sub-box requires a
    /// value in the original closed interval. Panics for an axis outside 0..3.
    pub fn left_half(&self, axis: usize, value: Real) -> Self {
        let mut max = self.max.clone();
        *axis_mut(&mut max, axis) = value;
        Self::new(self.min.clone(), max)
    }

    /// Replaces the lower coordinate with `value`. A sub-box requires a
    /// value in the original closed interval. Panics for an axis outside 0..3.
    pub fn right_half(&self, axis: usize, value: Real) -> Self {
        let mut min = self.min.clone();
        *axis_mut(&mut min, axis) = value;
        Self::new(min, self.max.clone())
    }
}

/// Validate caller-owned endpoints once before any spatial shortcut. An inversion
/// on any axis settles invalidity even after an earlier undecided comparison.
/// A successful receipt covers each box, including zero-width intervals.
pub(crate) fn validate_bounds_order<'a>(
    decisions: &DecisionContext,
    bounds: impl IntoIterator<Item = (&'a Point3, &'a Point3)>,
) -> HypermeshResult<()> {
    let mut unresolved = None;
    for (min, max) in bounds {
        for axis in 0..3 {
            match compare_real_decision(decisions, axis_ref(min, axis), axis_ref(max, axis)) {
                Ok(Ordering::Greater) => {
                    return Err(HypermeshError::InvertedBounds {
                        axis,
                        certainty: decisions.certainty(),
                    });
                }
                Ok(_) => {}
                Err(error @ HypermeshError::PredicateUndecided { .. }) => unresolved = Some(error),
                Err(error) => return Err(error),
            }
        }
    }
    unresolved.map_or(Ok(()), Err)
}

/// Borrow an xyz coordinate by its zero-based index. Panics outside 0..3.
pub(crate) fn axis_ref(point: &Point3, axis: usize) -> &Real {
    match axis {
        0 => &point.x,
        1 => &point.y,
        2 => &point.z,
        _ => panic!("axis must be 0, 1, or 2"),
    }
}

/// Borrow the selected xyz coordinate for replacement. Panics outside 0..3.
pub(crate) fn axis_mut(point: &mut Point3, axis: usize) -> &mut Real {
    match axis {
        0 => &mut point.x,
        1 => &mut point.y,
        2 => &mut point.z,
        _ => panic!("axis must be 0, 1, or 2"),
    }
}

/// Replace a derived coordinate of a point constructed on `plane` with the
/// exact value that an axis-aligned rational plane fixes.
///
/// The caller must have constructed `point` on `plane`; the replacement is
/// then the same value. A derived expression would carry its operands into
/// every later predicate, and an exact zero such as its difference from the
/// plane constant may have no proof. Coordinates that are already exact
/// rationals are kept.
pub(crate) fn retain_exact_axis_plane_coordinate(point: &mut Point3, plane: &Plane) {
    let Some(axis) = plane.exact_axis() else {
        return;
    };
    let derived = axis_mut(point, axis);
    if derived.exact_rational_ref().is_none()
        && let Ok(coordinate) = -&plane.offset / axis_ref(&plane.normal, axis)
    {
        *derived = coordinate;
    }
}

/// Graph traversal limit when comparing a compacted coordinate with its
/// construction; a larger graph counts as larger than any complete one.
const COMPACT_COORDINATE_NODE_LIMIT: usize = 1 << 12;

/// Stores each derived coordinate of a point constructed on the segment from
/// `start` to `end` as its exact normal form, when that has fewer expression
/// nodes than the construction or reduces to a stored rational. A
/// complete compact form also wins over an unfinished size traversal.
///
/// The normal form is Hyperreal's bounded Laurent polynomial in pi whose
/// coefficients are rational combinations of square roots of rationals
/// ([`Real::compact_pi_laurent`]); it equals the coordinate exactly and needs
/// no approximation. A coordinate in a fixed quadratic field, such as one of
/// a 30-degree rotation, then stays a few nodes deep however many crossings
/// produced it, so later predicates do not expand its arithmetic history
/// again. Exact rationals, a coordinate that an endpoint stores as the same
/// expression (constant along the segment, kept so that comparisons with it
/// stay structural) and values outside that form, such as sines of other
/// rational turns, keep their construction.
pub(crate) fn compact_derived_coordinates(point: &mut Point3, start: &Point3, end: &Point3) {
    for axis in 0..3 {
        let coordinate = axis_ref(point, axis);
        if coordinate.exact_rational_ref().is_some()
            || coordinate == axis_ref(start, axis)
            || coordinate == axis_ref(end, axis)
        {
            continue;
        }
        let Some(compact) = coordinate.compact_pi_laurent() else {
            continue;
        };
        let smaller = compact.exact_rational_ref().is_some() || {
            let compact = compact.representation_size(COMPACT_COORDINATE_NODE_LIMIT);
            let original = coordinate.representation_size(COMPACT_COORDINATE_NODE_LIMIT);
            compact.complete && (!original.complete || compact.nodes < original.nodes)
        };
        if smaller {
            *axis_mut(point, axis) = compact;
        }
    }
}

/// Form the Euclidean inner product as a three-term signed product sum.
pub(crate) fn dot_point(left: &Point3, right: &Point3) -> Real {
    Real::signed_product_sum(
        [true, true, true],
        [
            [&left.x, &right.x],
            [&left.y, &right.y],
            [&left.z, &right.z],
        ],
    )
}

/// Subtract corresponding xyz coordinates to construct the displacement.
pub(crate) fn sub_points(left: &Point3, right: &Point3) -> [Real; 3] {
    [&left.x - &right.x, &left.y - &right.y, &left.z - &right.z]
}

/// Construct the oriented cross product from three differences of products.
pub(crate) fn cross_arrays(left: &[Real; 3], right: &[Real; 3]) -> Point3 {
    Point3::new(
        Real::diff_of_products(&left[1], &right[2], &left[2], &right[1]),
        Real::diff_of_products(&left[2], &right[0], &left[0], &right[2]),
        Real::diff_of_products(&left[0], &right[1], &left[1], &right[0]),
    )
}

#[cfg(test)]
/// Plane construction, coordinate compaction and predicate equivalence controls.
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// Materialize a signed symbolic scale, then distinguish an unresolved
    /// finite weight from a certified zero independently of prior terminal use.
    #[test]
    fn affine_reconstruction_requires_a_proved_horizon() {
        let hidden = crate::test_uncertainty::terminal_zero(Real::zero());
        let near = hidden + Real::from(2).powi_i64(-1536).unwrap();
        let root = Real::from(2).sqrt().unwrap();
        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let decisions = DecisionContext::new(&MeshContext::new(policy));
            for weight in [root.clone(), -&root] {
                let point = HomogeneousPoint3::new(
                    weight.clone(),
                    &weight * Real::from(2),
                    0.into(),
                    weight,
                );
                let affine = affine_projective_point_decision(&decisions, &point).unwrap();
                for (coordinate, expected) in [(&affine.x, 1), (&affine.y, 2), (&affine.z, 0)] {
                    assert_eq!(
                        hyperlimit::compare_reals(coordinate, &Real::from(expected), policy)
                            .value(),
                        Some(Ordering::Equal)
                    );
                }
                assert_eq!(decisions.certainty(), MeshCertainty::Certified);
            }
            let point = HomogeneousPoint3::new(1.into(), 0.into(), 0.into(), near.clone());
            assert!(matches!(
                affine_projective_point_decision(&decisions, &point),
                Err(HypermeshError::PredicateUndecided { .. })
            ));
            let horizon = HomogeneousPoint3::new(1.into(), 0.into(), 0.into(), 0.into());
            assert_eq!(
                affine_projective_point_decision(&decisions, &horizon),
                Err(HypermeshError::PointAtInfinity)
            );
            let null = HomogeneousPoint3::new(0.into(), 0.into(), 0.into(), 0.into());
            assert_eq!(
                affine_projective_point_decision(&decisions, &null),
                Err(HypermeshError::InvalidHomogeneousPoint)
            );
        }
    }

    /// Compare the old structural-zero rule on the rational generator domain.
    fn previous_points_are_nondegenerate(p0: &Point3, p1: &Point3, p2: &Point3) -> bool {
        let u = sub_points(p1, p0);
        let v = sub_points(p2, p0);
        [[1, 2, 2, 1], [2, 0, 0, 2], [0, 1, 1, 0]]
            .into_iter()
            .any(|[ua, vb, ub, va]| {
                !Real::diff_of_products(&u[ua], &v[vb], &u[ub], &v[va]).definitely_zero()
            })
    }

    #[test]
    /// Check graph size and exact equality while preserving shared or unrecognized coordinates.
    fn derived_coordinates_take_their_smaller_exact_normal_form() {
        let root = Real::from(3).sqrt().unwrap();
        // (1 + sqrt 3)(2 + sqrt 3)...(6 + sqrt 3), built factor by factor:
        // a deep graph whose value is a + b sqrt(3).
        let deep = (1..=6).fold(Real::one(), |product, factor| {
            product * (Real::from(factor) + &root)
        });
        let rational = Real::from(7);
        // sin(pi/18) times a radical is outside the normal form.
        let sine = Real::new(Rational::fraction(1, 18).unwrap()).sin_pi() * &deep;
        let shared = &root * Real::from(5) + Real::from(2);
        let start = Point3::new(Real::zero(), shared.clone(), Real::zero());
        let end = Point3::new(Real::one(), shared.clone(), Real::one());
        for third in [rational.clone(), sine.clone()] {
            let mut point = Point3::new(deep.clone(), shared.clone(), third.clone());
            compact_derived_coordinates(&mut point, &start, &end);
            let size = |value: &Real| value.representation_size(1 << 12);
            // 19 nodes at depth 8 become a + b sqrt(3): 6 nodes at depth 4.
            assert_eq!((size(&deep).nodes, size(&deep).depth), (19, 8));
            assert_eq!((size(&point.x).nodes, size(&point.x).depth), (6, 4));
            assert_eq!(
                hyperlimit::compare_reals(&point.x, &deep, hyperlimit::PredicatePolicy::STRICT)
                    .value(),
                Some(std::cmp::Ordering::Equal)
            );
            // A coordinate constant along the segment keeps its shared
            // expression; a rational and a sine outside the normal form keep
            // theirs.
            assert!(point.y == shared);
            assert!(point.z == third);
        }
    }

    #[test]
    /// Recover y = 3 from a normal scaled by two.
    fn axis_split_value_handles_non_unit_normal_exactly() {
        let plane =
            Plane::from_coefficients(Real::from(0), Real::from(2), Real::from(0), Real::from(-6));

        let split = plane
            .axis_split_value(&crate::test_support::APPROXIMATE_CONTEXT)
            .unwrap();
        assert_eq!(split.value, Some((1, Real::from(3))));
        assert_eq!(split.certainty, MeshCertainty::Certified);
    }

    #[test]
    /// Compare direct and materialized tests on a triangle and a collinear triple.
    fn point_nondegeneracy_matches_materialized_plane_validation() {
        let point = |x, y, z| Point3::new(Real::from(x), Real::from(y), Real::from(z));
        let cases = [
            [point(0, 0, 0), point(2, 0, 0), point(0, 3, 0)],
            [point(1, 1, 1), point(2, 2, 2), point(3, 3, 3)],
        ];

        for [a, b, c] in cases {
            assert_eq!(
                Plane::decide_points_are_nondegenerate(
                    &crate::test_support::approximate_decisions(),
                    &a,
                    &b,
                    &c,
                )
                .unwrap(),
                Plane::from_points(&a, &b, &c)
                    .decide_is_valid(&crate::test_support::approximate_decisions())
                    .unwrap()
            );
        }
    }

    #[test]
    /// Check positive scale removal and certified incidence for axial and oblique triples.
    fn wide_dyadic_plane_uses_primitive_normal_before_offset_construction() {
        let denominator = Rational::new(2)
            .powi(2048_i64.into())
            .expect("fixture exponent is positive");
        let scale = (&denominator + Rational::one()) / &denominator;
        let scaled = |value| Real::from(Rational::new(value) * &scale);
        let zero = Real::zero();
        let points = [
            Point3::new(scaled(2), zero.clone(), zero.clone()),
            Point3::new(scaled(2), scaled(1), zero.clone()),
            Point3::new(scaled(2), zero.clone(), scaled(1)),
        ];

        let plane = Plane::from_points(&points[0], &points[1], &points[2]);
        assert_eq!(plane.normal, Point3::new(Real::one(), zero.clone(), zero));
        assert_eq!(plane.offset, -scaled(2));

        let oblique_points = [
            Point3::new(scaled(1), Real::zero(), Real::zero()),
            Point3::new(Real::zero(), scaled(1), Real::zero()),
            Point3::new(Real::zero(), Real::zero(), scaled(1)),
        ];
        let oblique =
            Plane::from_points(&oblique_points[0], &oblique_points[1], &oblique_points[2]);
        assert_eq!(
            oblique.normal,
            Point3::new(Real::one(), Real::one(), Real::one())
        );
        assert_eq!(oblique.offset, -scaled(1));

        for policy in [
            hyperlimit::PredicatePolicy::STRICT,
            hyperlimit::PredicatePolicy::APPROXIMATE_512,
        ] {
            let outcome = classify_point(&MeshContext::new(policy), &points[0], &plane).unwrap();
            assert_eq!(outcome.value, Classification::On);
            assert_eq!(outcome.certainty, crate::MeshCertainty::Certified);
            let outcome =
                classify_point(&MeshContext::new(policy), &oblique_points[0], &oblique).unwrap();
            assert_eq!(outcome.value, Classification::On);
            assert_eq!(outcome.certainty, crate::MeshCertainty::Certified);
        }
    }

    proptest! {
        #[test]
        /// Compare generated finite rational triples with the original cross-product rule.
        fn optimized_point_nondegeneracy_matches_previous_exact_rational_path(
            coordinates in proptest::array::uniform9((-50_i32..=50, 1_u32..=11))
        ) {
            let coordinates = coordinates.map(|(numerator, denominator)| {
                (Real::from(numerator) / Real::from(denominator))
                    .expect("the generated denominator is positive")
            });
            let [x0, y0, z0, x1, y1, z1, x2, y2, z2] = coordinates;
            let p0 = Point3::new(x0, y0, z0);
            let p1 = Point3::new(x1, y1, z1);
            let p2 = Point3::new(x2, y2, z2);

            prop_assert_eq!(
                Plane::decide_points_are_nondegenerate(
                    &crate::test_support::approximate_decisions(),
                    &p0,
                    &p1,
                    &p2,
                )
                .unwrap(),
                previous_points_are_nondegenerate(&p0, &p1, &p2)
            );
        }
    }
}
