//! Spatial algebra keeps rational forms and positive square-root branches.

use super::*;
use hypercurve::{CurvePoint2, CurvePointRationalForm2 as Form, ExactCurveResult};
use std::borrow::Cow;

/// Rational numerators and an optional common positive square-root denominator.
/// Borrow existing recipes for the duration of a query. Only newly
/// projected coordinates and products of divisors need temporary owners.
struct Parts<'a> {
    /// Three Cartesian numerator forms, in x, y, z order.
    coordinates: Cow<'a, [Form; 3]>,
    /// Absent for unscaled forms, otherwise the square of their common positive divisor.
    divisor_squared: Option<Cow<'a, PositiveForm>>,
}

/// Build x, y and z in order, propagating the first failed coordinate query.
fn forms3(mut f: impl FnMut(usize) -> GeometryResult<Form>) -> GeometryResult<[Form; 3]> {
    Ok([f(0)?, f(1)?, f(2)?])
}

/// Accumulate the three terms in Cartesian order. Release the first
/// two terms before constructing the third, retaining their operand
/// history in the running sum.
fn sum3(mut term: impl FnMut(usize) -> ExactCurveResult<Form>) -> ExactCurveResult<Form> {
    let xy = term(0)?.add(&term(1)?)?;
    xy.add(&term(2)?)
}

/// Form the dot product of three rational coordinate forms with a represented spatial direction.
fn linear(coordinates: &[Form; 3], direction: &Vector3) -> GeometryResult<Form> {
    Ok(sum3(|i| coordinates[i].scaled(&direction[i]))?)
}

/// Multiply and sum coordinate pairs, propagating unavailable common fields and denominator failures.
fn dot(first: &[Form; 3], second: &[Form; 3]) -> ExactCurveResult<Form> {
    sum3(|i| first[i].multiply(&second[i]))
}

/// Apply the three rows of the affine map’s linear part to the original coordinate forms.
pub(super) fn transform_forms(coordinates: &[Form; 3], map: &Matrix4) -> GeometryResult<[Form; 3]> {
    let columns = [
        map.transform_direction3(&Vector3::x()),
        map.transform_direction3(&Vector3::y()),
        map.transform_direction3(&Vector3::z()),
    ];
    forms3(|i| {
        linear(
            coordinates,
            &Vector3::new([
                columns[0][i].clone(),
                columns[1][i].clone(),
                columns[2][i].clone(),
            ]),
        )
    })
}

impl PositiveForm {
    /// Certify a strictly positive radicand. Zero denotes a degenerate vector and a negative value is out of range.
    fn require(form: Form) -> GeometryResult<Self> {
        match form.compare_to_real(&Real::zero())? {
            Ordering::Greater => Ok(Self(form)),
            Ordering::Equal => Err(GeometryError::DegenerateVector),
            Ordering::Less => Err(GeometryError::Numeric(hyperreal::Problem::OutOfRange)),
        }
    }
    /// Copy the proved radicand for a new owner without replaying its sign.
    pub(super) fn try_clone(&self) -> GeometryResult<Self> {
        Ok(Self(self.0.try_clone()?))
    }

    /// Multiply guarded radicands. Strict positivity follows from both operand proofs.
    fn product(&self, other: &Self) -> GeometryResult<Self> {
        // Positive * positive is positive. Both original proofs and guards are
        // retained by the form arithmetic; no fresh approximate sign is used.
        Ok(Self(self.0.multiply(&other.0)?))
    }
}

/// Combine square-root denominators, using one for each absent divisor.
fn product_divisors<'a>(
    first: Option<&'a PositiveForm>,
    second: Option<&'a PositiveForm>,
) -> GeometryResult<Option<Cow<'a, PositiveForm>>> {
    Ok(match (first, second) {
        (Some(a), Some(b)) => Some(Cow::Owned(a.product(b)?)),
        (Some(a), None) | (None, Some(a)) => Some(Cow::Borrowed(a)),
        (None, None) => None,
    })
}

/// Compare a/sqrt(q) with an authored c. q has a retained positive proof.
fn compare_quotient(a: &Form, q: Option<&PositiveForm>, c: &Real) -> GeometryResult<Ordering> {
    let Some(q) = q else {
        return Ok(a.compare_to_real(c)?);
    };
    let sign = a.compare_to_real(&Real::zero())?;
    let other = decided_order(compare_reals(c, &Real::zero(), crate::STRICT_PREDICATES))?;
    if sign != other {
        return Ok(sign.cmp(&other));
    }
    if sign == Ordering::Equal {
        return Ok(Ordering::Equal);
    }
    let square = a.multiply(a)?.subtract(&q.0.scaled(&(c * c))?)?;
    let order = square.compare_to_real(&Real::zero())?;
    Ok(if sign == Ordering::Less {
        order.reverse()
    } else {
        order
    })
}

/// Compare signed root-scaled coordinates. Only square after deciding both signs and reverse the squared order for two negative values.
fn compare_coordinates(
    a: &Form,
    qa: Option<&PositiveForm>,
    b: &Form,
    qb: Option<&PositiveForm>,
) -> GeometryResult<Ordering> {
    if qa.is_none() && qb.is_none() {
        // Align the original shared coordinate field before comparing. A
        // scalar-image comparison would unnecessarily construct independent
        // selected roots for two expressions of the same source.
        return Ok(a.subtract(b)?.compare_to_real(&Real::zero())?);
    }
    let first = a.compare_to_real(&Real::zero())?;
    let second = b.compare_to_real(&Real::zero())?;
    if first != second {
        return Ok(first.cmp(&second));
    }
    if first == Ordering::Equal {
        return Ok(Ordering::Equal);
    }
    let mut left = a.multiply(a)?;
    let mut right = b.multiply(b)?;
    if let Some(q) = qb {
        left = left.multiply(&q.0)?;
    }
    if let Some(q) = qa {
        right = right.multiply(&q.0)?;
    }
    let order = left.subtract(&right)?.compare_to_real(&Real::zero())?;
    Ok(if first == Ordering::Less {
        order.reverse()
    } else {
        order
    })
}

impl GeometricVector3 {
    /// Express all components as rational forms with a common positive root divisor. A selected parallel without a rational speed image can decline.
    fn parts(&self) -> GeometryResult<Parts<'_>> {
        let coordinates = match &self.data {
            VectorData3::Represented(vector) => {
                let origin: CurvePoint2 = hypercurve::Point2::from_values(0, 0).into();
                forms3(|i| {
                    Ok(origin.rational_form(
                        tensor::constant_pullback(vector[i].clone())?,
                        tensor::constant_pullback(Real::one())?,
                    )?)
                })?
            }
            VectorData3::Planar(image) => {
                let point = image.value.coordinate_image()?;
                planar_forms(&point, &image.u, &image.v)?
            }
            VectorData3::NativeDerivative(image) => {
                let derivative = |axis| -> GeometryResult<CurvePoint2> {
                    Ok(image
                        .curve
                        .projection(axis)?
                        .derivatives_at(&image.parameter.curve_parameter(), image.order)?
                        .pop()
                        .expect("positive derivative order")
                        .coordinate_image()?)
                };
                let xy = derivative(Axis::X)?;
                let xz = derivative(Axis::Z)?;
                let coordinates = [
                    xy.rational_form(
                        tensor::u_pullback()?,
                        tensor::constant_pullback(Real::one())?,
                    )?,
                    xy.rational_form(
                        tensor::v_pullback()?,
                        tensor::constant_pullback(Real::one())?,
                    )?,
                    xz.rational_form(
                        tensor::v_pullback()?,
                        tensor::constant_pullback(Real::one())?,
                    )?,
                ];
                match &image.transform {
                    Some(map) => transform_forms(&coordinates, map)?,
                    None => coordinates,
                }
            }
            VectorData3::Joint(image) => {
                return Ok(Parts {
                    coordinates: Cow::Borrowed(&image.coordinates),
                    divisor_squared: None,
                });
            }
            VectorData3::RootScaled(image) => {
                let mut parts = image.source.parts()?;
                parts.divisor_squared = Some(match parts.divisor_squared {
                    None => Cow::Borrowed(&image.divisor_squared),
                    Some(inner) => Cow::Owned(inner.product(&image.divisor_squared)?),
                });
                return Ok(parts);
            }
        };
        Ok(Parts {
            coordinates: Cow::Owned(coordinates),
            divisor_squared: None,
        })
    }

    /// Own a cross product independently of both inputs. A new radicand
    /// moves into the result. A single inherited one needs a checked copy
    /// of its original grids, including all denominator exclusions.
    fn from_product(
        coordinates: [Form; 3],
        divisor: Option<Cow<'_, PositiveForm>>,
    ) -> GeometryResult<Self> {
        let source = Self::from_forms(coordinates);
        let divisor_squared = match divisor {
            None => return Ok(source),
            Some(Cow::Owned(value)) => value,
            Some(Cow::Borrowed(value)) => value.try_clone()?,
        };
        Ok(Self {
            data: VectorData3::RootScaled(Box::new(RootScaledVector3 {
                source,
                divisor_squared,
            })),
        })
    }

    /// Compare a linear combination of the joint numerators after accounting for the positive divisor.
    pub(super) fn linear_query(&self, direction: &Vector3, rhs: &Real) -> GeometryResult<Ordering> {
        let parts = self.parts()?;
        compare_quotient(
            &linear(&parts.coordinates, direction)?,
            parts.divisor_squared.as_deref(),
            rhs,
        )
    }

    /// Compares the exact dot product with an authored value. Correlated
    /// fields and positive root divisors survive the comparison. Unavailable
    /// joins of different selected fields return a typed blocker.
    /// When a represented operand joins a selected one, each stored
    /// component enters as a constant over one. A refused coefficient
    /// table stops the comparison with numeric exhaustion.
    /// A structurally zero right-hand side needs only oriented directions, so it also
    /// admits selected parallel vectors whose radical speeds are unavailable.
    pub fn compare_dot(&self, other: &Self, rhs: &Real) -> GeometryResult<Ordering> {
        crate::context::strict(|| {
            if let (Some(a), Some(b)) = (self.try_coordinates(), other.try_coordinates()) {
                return decided_order(compare_reals(&a.dot(b), rhs, crate::STRICT_PREDICATES));
            }
            let directions;
            let (first, second) = if rhs.definitely_zero() {
                // Both factors discarded here are proved positive; the dot
                // product's sign and zero set are unchanged.
                directions = (self.normal_direction()?, other.normal_direction()?);
                (directions.0.as_ref(), directions.1.as_ref())
            } else {
                (self, other)
            };
            let a = &first.parts()?;
            let b = &second.parts()?;
            let value = dot(&a.coordinates, &b.coordinates)?;
            let q = product_divisors(a.divisor_squared.as_deref(), b.divisor_squared.as_deref())?;
            compare_quotient(&value, q.as_deref(), rhs)
        })
    }

    /// Compare the sum of the squared coordinates with an exact scalar, dividing
    /// by the squared root divisor when present. A selected parallel with only
    /// a usable direction can report an analytic-parallel evaluation blocker.
    pub fn compare_squared_length(&self, rhs: &Real) -> GeometryResult<Ordering> {
        crate::context::strict(|| {
            if let Some(v) = self.try_coordinates() {
                return decided_order(compare_reals(
                    &v.norm_squared(),
                    rhs,
                    crate::STRICT_PREDICATES,
                ));
            }
            let parts = self.parts()?;
            let mut value = dot(&parts.coordinates, &parts.coordinates)?;
            if let Some(q) = parts.divisor_squared {
                value = value.divide(&q.0)?;
            }
            Ok(value.compare_to_real(rhs)?)
        })
    }

    /// Returns the exact cross product, retaining shared selected fields and
    /// positive square-root factors. No normalized-coordinate approximation is used.
    /// A single inherited divisor is copied with its original pole guards.
    /// With two divisors the result retains their product and both proofs.
    pub fn cross(&self, other: &Self) -> GeometryResult<Self> {
        crate::context::strict(|| {
            if let (Some(a), Some(b)) = (self.try_coordinates(), other.try_coordinates()) {
                return Ok(Self::from_coordinates(a.cross(b)));
            }
            let a = self.parts()?;
            let b = other.parts()?;
            let coordinates = forms3(|i| {
                let j = (i + 1) % 3;
                let k = (i + 2) % 3;
                Ok(a.coordinates[j]
                    .multiply(&b.coordinates[k])?
                    .subtract(&a.coordinates[k].multiply(&b.coordinates[j])?)?)
            })?;
            Self::from_product(
                coordinates,
                product_divisors(a.divisor_squared.as_deref(), b.divisor_squared.as_deref())?,
            )
        })
    }

    /// Obtain an independent direction before constructing the norm.
    /// A freshly lifted planar vector already owns its grids. An existing
    /// joint vector requires a checked copy. Keep this temporary storage
    /// out of the subsequent squared-length calculation.
    #[inline(never)]
    fn owned_direction(&self) -> GeometryResult<Self> {
        match self.normal_direction()? {
            Cow::Borrowed(Self {
                data: VectorData3::Joint(image),
            }) => Ok(Self::from_forms(forms3(|i| {
                Ok(image.coordinates[i].try_clone()?)
            })?)),
            direction => Ok(direction.into_owned()),
        }
    }

    /// Returns a unit vector in the same direction. The zero vector returns
    /// [`GeometryError::DegenerateVector`]. Selected coordinates retain the
    /// proved positive square-root divisor, so the stored-coordinate view may
    /// remain unavailable even when all vector queries are exact.
    /// An existing positive divisor cancels before the norm is formed.
    /// The result owns the numerator forms independently of the input.
    pub fn normalized(&self) -> GeometryResult<Self> {
        crate::context::strict(|| {
            let source = self.owned_direction()?;
            if let Some(vector) = source.try_coordinates() {
                if decided_order(compare_reals(
                    &vector.norm_squared(),
                    &Real::zero(),
                    crate::STRICT_PREDICATES,
                ))? == Ordering::Equal
                {
                    return Err(GeometryError::DegenerateVector);
                }
                return Ok(Self::from_coordinates(
                    vector.normalize().map_err(GeometryError::Numeric)?,
                ));
            }
            let parts = source.parts()?;
            debug_assert!(parts.divisor_squared.is_none());
            let divisor_squared =
                PositiveForm::require(dot(&parts.coordinates, &parts.coordinates)?)?;
            Ok(Self {
                data: VectorData3::RootScaled(Box::new(RootScaledVector3 {
                    source,
                    divisor_squared,
                })),
            })
        })
    }

    /// Proves equality of the three vector coordinates, including positive
    /// radical divisors. A failed field proof stays a typed failure.
    pub fn equals(&self, other: &Self) -> GeometryResult<bool> {
        crate::context::strict(|| {
            if let (Some(a), Some(b)) = (self.try_coordinates(), other.try_coordinates()) {
                for i in 0..3 {
                    if decided_order(compare_reals(&a[i], &b[i], crate::STRICT_PREDICATES))?
                        != Ordering::Equal
                    {
                        return Ok(false);
                    }
                }
                return Ok(true);
            }
            let a = self.parts()?;
            let b = other.parts()?;
            for i in 0..3 {
                if compare_coordinates(
                    &a.coordinates[i],
                    a.divisor_squared.as_deref(),
                    &b.coordinates[i],
                    b.divisor_squared.as_deref(),
                )? != Ordering::Equal
                {
                    return Ok(false);
                }
            }
            Ok(true)
        })
    }

    /// Retain an oriented, positively proportional vector. Strip positive root divisors and resolve the signed direction of a selected parallel.
    /// Borrow the original direction wherever it is already available.
    /// A planar lift owns its newly constructed coordinate forms.
    pub(in crate::geometry) fn normal_direction(&self) -> GeometryResult<Cow<'_, Self>> {
        match &self.data {
            VectorData3::RootScaled(image) => image.source.normal_direction(),
            VectorData3::Planar(image) => Ok(Cow::Owned(Self::from_forms(planar_forms(
                &image.value.direction_image()?,
                &image.u,
                &image.v,
            )?))),
            _ => Ok(Cow::Borrowed(self)),
        }
    }

    /// Form du·Ru + dv·Rv in the incident UV field. Root-scaled partials and unavailable joint coordinates report typed failures.
    pub(in crate::geometry) fn chain_rule(
        u: &Self,
        v: &Self,
        direction: &CurveVector2,
    ) -> GeometryResult<Self> {
        let velocity = direction.coordinate_image()?;
        let a = velocity.rational_form(
            tensor::u_pullback()?,
            tensor::constant_pullback(Real::one())?,
        )?;
        let b = velocity.rational_form(
            tensor::v_pullback()?,
            tensor::constant_pullback(Real::one())?,
        )?;
        let u = u.parts()?;
        let v = v.parts()?;
        if u.divisor_squared.is_some() || v.divisor_squared.is_some() {
            return Err(GeometryError::UnsupportedSelectedEvaluation);
        }
        Ok(Self::from_forms(forms3(|i| {
            Ok(u.coordinates[i]
                .multiply(&a)?
                .add(&v.coordinates[i].multiply(&b)?)?)
        })?))
    }
}

/// Lift the two coordinates of one selected planar point through the spatial basis in each Cartesian direction.
fn planar_forms(point: &CurvePoint2, u: &Vector3, v: &Vector3) -> GeometryResult<[Form; 3]> {
    forms3(|i| {
        Ok(point.rational_form(
            tensor::affine_pullback(Real::zero(), u[i].clone(), v[i].clone())?,
            tensor::constant_pullback(Real::one())?,
        )?)
    })
}

#[cfg(test)]
mod tests {
    //! Retain signs, original pole guards and common positive divisors.
    use super::*;

    /// The selected t³ = 1/2 is positive. Keep t²/t as a guarded query
    /// so the vector (-3t,4t,0) has an excluded point even in its zero component.
    fn guarded_direction() -> GeometricVector3 {
        let point = crate::geometry::selected_pcurves::selected()
            .affine_point(1.into(), 0.into(), 0.into(), 0.into())
            .unwrap();
        let t = tensor::u_pullback().unwrap();
        let quotient = point
            .rational_form(
                hypersolve::bivariate_arithmetic::bivariate_multiply(&t, &t),
                t,
            )
            .unwrap();
        GeometricVector3::from_forms([-3, 4, 0].map(|c| quotient.scaled(&c.into()).unwrap()))
    }

    /// Read-only consumers must use the retained grids, including through
    /// the numerator of a normalized vector. Borrowing is not a sign proof.
    #[test]
    fn joint_queries_borrow_the_original_forms() {
        let vector = guarded_direction();
        let VectorData3::Joint(image) = &vector.data else {
            unreachable!()
        };
        let parts = vector.parts().unwrap();
        for i in 0..3 {
            assert!(std::ptr::eq(&parts.coordinates[i], &image.coordinates[i]));
        }
        assert!(parts.divisor_squared.is_none());
    }

    /// No new copy of the positivity certificate is needed for a length query.
    #[test]
    fn root_queries_borrow_the_original_guard() {
        let unit = guarded_direction().normalized().unwrap();
        let VectorData3::RootScaled(image) = &unit.data else {
            unreachable!()
        };
        let parts = unit.parts().unwrap();
        assert!(std::ptr::eq(
            &parts.divisor_squared.as_ref().unwrap().0,
            &image.divisor_squared.0
        ));
        assert_eq!(unit.compare_squared_length(&1.into()), Ok(Ordering::Equal));
    }

    /// Consume products after both inputs drop. A unit vector crossed
    /// with +z is (4/5,3/5,0). Crossing those two unit vectors gives -z.
    #[test]
    fn signed_products_retain_source_guards_and_positive_divisors() {
        for policy in [
            hypercurve::PredicatePolicy::STRICT,
            hypercurve::PredicatePolicy::APPROXIMATE_512,
        ] {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::reset();
            let check = || {
                hypercurve::evaluate_under(policy, || {
                    let unit = guarded_direction().normalized().unwrap();
                    let axis = GeometricVector3::from_coordinates(Vector3::z());
                    assert_eq!(
                        unit.compare_coordinate(Axis::X, &(-1).into()),
                        Ok(Ordering::Greater)
                    );
                    assert_eq!(
                        unit.compare_coordinate(Axis::X, &0.into()),
                        Ok(Ordering::Less)
                    );
                    assert_eq!(unit.compare_dot(&axis, &0.into()), Ok(Ordering::Equal));
                    assert_eq!(unit.compare_dot(&unit, &1.into()), Ok(Ordering::Equal));
                    let other = unit.cross(&axis).unwrap();
                    assert_eq!(
                        other.compare_linear_form(
                            &Vector3::new([4.into(), 3.into(), 0.into()]),
                            &5.into()
                        ),
                        Ok(Ordering::Equal)
                    );
                    let product = unit.cross(&other).unwrap();
                    drop((unit, other));
                    assert_eq!(
                        product.compare_coordinate(Axis::Z, &(-1).into()),
                        Ok(Ordering::Equal)
                    );
                    let parts = product.parts().unwrap();
                    let squared = &parts.divisor_squared.as_ref().unwrap().0;
                    let (left, right) = squared.operands().unwrap();
                    let pole = CurvePoint2::from(hypercurve::Point2::from_values(0, 0));
                    for form in [squared, left, right, &parts.coordinates[2]] {
                        assert!(matches!(
                            pole.rational_form(
                                form.numerator().clone(),
                                form.denominator().clone()
                            ),
                            Err(hypercurve::ExactCurveError::Invalid {
                                cause: hypercurve::CurveError::ZeroRationalPointDenominator,
                                ..
                            })
                        ));
                    }
                })
            };
            #[cfg(feature = "dispatch-trace")]
            let result = hyperreal::dispatch_trace::with_recording(check);
            #[cfg(not(feature = "dispatch-trace"))]
            let result = check();
            assert!(result.certified().is_some());
            #[cfg(feature = "dispatch-trace")]
            {
                let trace = hyperreal::dispatch_trace::take_trace();
                assert_eq!(
                    trace.path_count("hypercurve", "point-polynomial-sign", "dispatch"),
                    103
                );
                assert_eq!(
                    trace.path_count(
                        "hypercurve",
                        "algebraic-parameter-sign",
                        "retained-interval-sign"
                    ),
                    25
                );
            }
        }
    }
}
