//! Rational queries dispatch through the original joint point authority.

use super::*;
use hypersolve::bivariate_arithmetic::{
    bivariate_add, bivariate_compose, bivariate_multiply, bivariate_scale, bivariate_subtract,
};

/// A rational scalar expression over the two coordinates of one retained point.
/// The consumer must establish that its denominator is nonzero on that selection.
#[derive(Clone, Debug)]
pub(crate) struct PointFormSource2 {
    /// Point whose correlated coordinates supply the two polynomial variables.
    pub(crate) source: CurvePoint2,
    /// Polynomial evaluated above the fraction bar at the retained point.
    pub(crate) numerator: BivariatePolynomial,
    /// Polynomial whose zeros exclude a point from the quotient domain.
    pub(crate) denominator: BivariatePolynomial,
}

impl PointFormSource2 {
    /// Store the source and both polynomials without evaluating the quotient or its guard.
    pub(crate) fn new(
        source: CurvePoint2,
        numerator: BivariatePolynomial,
        denominator: BivariatePolynomial,
    ) -> Self {
        Self {
            source,
            numerator,
            denominator,
        }
    }

    /// Test identity first, then structural equality. A negative result
    /// merely requires alignment and says nothing about geometric equality.
    pub(crate) fn same_source(&self, other: &Self) -> bool {
        self.source.shares_storage(&other.source) || self.source == other.source
    }

    /// Preserve the exact query and its point selection for another owner.
    pub(crate) fn checked_copy(&self) -> Classification<Self> {
        Self::copy_from(&self.source, &self.numerator, &self.denominator)
    }

    /// Retain both borrowed grids unchanged or propagate a refused row or grid.
    fn copy_from(
        source: &CurvePoint2,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> Classification<Self> {
        Classification::Decided(Self::new(
            source.clone(),
            decided!(crate::storage::copy_bivariate(numerator)),
            decided!(crate::storage::copy_bivariate(denominator)),
        ))
    }
}

/// Similarities and represented procedural displacements can transport a
/// joint point field without separating its coordinates. This is only a
/// dispatch hint; the queried determinant still
/// validates the retained maps, guards and policy in that field.
pub(crate) fn point_retains_joint_field(point: &CurvePoint2) -> bool {
    match &point.0 {
        CurvePointData2::Polynomial(_) | CurvePointData2::RationalImage(_) => true,
        CurvePointData2::Similarity(image) => point_retains_joint_field(&image.data.source),
        CurvePointData2::Endpoint(endpoint) => match endpoint.fragment.as_ref() {
            crate::BezierSplitFragment2::AlgebraicChord(chord) => {
                point_retains_joint_field(if endpoint.start {
                    chord.start()
                } else {
                    chord.end()
                })
            }
            crate::BezierSplitFragment2::AlgebraicCuspSemicircle(fragment) => {
                let frame = &fragment.data.semicircle.data.frame;
                frame
                    .chord_normal()
                    .is_some_and(|frame| point_retains_joint_field(&frame.center))
                    || frame.selected_radial().is_some_and(|frame| {
                        frame
                            .center_parameter
                            .retained_point_evidence()
                            .is_some_and(point_retains_joint_field)
                    })
            }
            _ => false,
        },
        CurvePointData2::AlgebraicChordParallel(point) => point.uses_selected_field(),
        CurvePointData2::AlgebraicChordPair(point) => point.uses_selected_field(),
        CurvePointData2::AlgebraicCuspChordDerived(point) => {
            point
                .data
                .source
                .retained_point()
                .as_ref()
                .is_some_and(point_retains_joint_field)
                || point
                    .data
                    .source
                    .semicircle()
                    .data
                    .frame
                    .chord_normal()
                    .is_some_and(|frame| point_retains_joint_field(&frame.center))
        }
        _ => false,
    }
}

/// Express the two original values as x and y of their joined point.
/// The unit weights belong to these new coordinate queries. The point
/// itself retains the original denominators, including every pole guard.
/// A refused grid or row drops the entire pair.
fn coordinate_queries(source: CurvePoint2) -> Classification<[PointFormSource2; 2]> {
    use crate::storage::{coordinate_grid, copy_bivariate, first_variable};
    let one = decided!(first_variable(&[Real::one()]));
    let x = decided!(coordinate_grid(crate::Axis2::X));
    let weight = decided!(copy_bivariate(&one));
    let y = decided!(coordinate_grid(crate::Axis2::Y));
    crate::policy::decided_after_work([
        PointFormSource2::new(source.clone(), x, weight),
        PointFormSource2::new(source, y, one),
    ])
}

/// Aligns source-bound queries using their retained coordinate maps. The
/// caller keeps the original immutable inputs and denominator guards; these
/// pulled-back forms are temporary predicate views, not replacement points.
pub(crate) fn common_point_form_sources(
    first: PointFormSource2,
    second: PointFormSource2,
    policy: &CurveContext,
) -> CurveResult<Classification<[PointFormSource2; 2]>> {
    if first.same_source(&second) {
        return Ok(Classification::Decided([first, second]));
    }
    align_distinct_form_sources([first, second], policy)
}

/// Pull structurally distinct sources back in one sign scope. Keep the
/// originals for the joint-field fallback without cloning either grid.
pub(crate) fn align_distinct_form_sources(
    original: [PointFormSource2; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<[PointFormSource2; 2]>> {
    let mut scope = PointSignScope::new(policy);
    let mut pull = |input: &PointFormSource2| -> CurveResult<Classification<PointFormSource2>> {
        let mut form = decided!(
            scope.form_source(&input.source, &input.numerator, &input.denominator)?,
            Ok
        );
        if let Some(point) = form.source.coordinates() {
            let evaluate = |grid: &BivariatePolynomial| {
                let value = bivariate_evaluate_exact(grid, point.x(), point.y());
                let row = decided!(crate::storage::singleton(value));
                crate::storage::singleton(row).map(BivariatePolynomial::new)
            };
            form.numerator = decided!(evaluate(&form.numerator), Ok);
            form.denominator = decided!(evaluate(&form.denominator), Ok);
        }
        Ok(Classification::Decided(form))
    };
    let mut first = decided!(pull(&original[0])?, Ok);
    let mut second = decided!(pull(&original[1])?, Ok);
    let constant = |polynomial: &BivariatePolynomial| {
        polynomial.coefficients.iter().enumerate().all(|(i, row)| {
            row.iter()
                .enumerate()
                .all(|(j, coefficient)| (i == 0 && j == 0) || coefficient.definitely_zero())
        })
    };
    if constant(&first.numerator) && constant(&first.denominator) {
        first.source = second.source.clone();
    } else if constant(&second.numerator) && constant(&second.denominator) {
        second.source = first.source.clone();
    }
    if first.same_source(&second) {
        return Ok(Classification::Decided([first, second]));
    }
    // Equality is only an alignment shortcut here. Query-pair coordinates
    // already have a common selected-field route; comparing both projected
    // coordinates first can rebuild an unnecessary tower of root decisions.
    let query_pair = |point: &CurvePoint2| {
        matches!(&point.0, CurvePointData2::Polynomial(point) if point.has_query_authority())
            || matches!(&point.0, CurvePointData2::AlgebraicChordParallel(point) if point.uses_selected_field())
    };
    let same_point = if query_pair(&first.source) || query_pair(&second.source) {
        None
    } else {
        Some(first.source.same_point(&second.source, policy))
    };
    if same_point == Some(Classification::Decided(true)) {
        return Ok(Classification::Decided([first, second]));
    }
    if let Some(Classification::Uncertain(reason)) = same_point
        && reason.is_resource_failure()
    {
        return Ok(Classification::Uncertain(reason));
    }
    let joined =
        crate::polynomial_point::PolynomialPoint2::from_queries(original.each_ref(), policy)?;
    drop(original);
    match joined {
        Classification::Decided(source) => return Ok(coordinate_queries(source)),
        Classification::Uncertain(UncertaintyReason::Unsupported) => {}
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    Ok(
        match same_point.unwrap_or_else(|| first.source.same_point(&second.source, policy)) {
            Classification::Decided(true) => Classification::Decided([first, second]),
            Classification::Decided(false) => {
                Classification::Uncertain(UncertaintyReason::Unsupported)
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        },
    )
}

/// Subtract two source-bound quotients after aligning their points. Equal denominators
/// are retained once. Other denominators enter the product in the result.
fn point_form_difference(
    first: PointFormSource2,
    second: PointFormSource2,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    Ok(
        common_point_form_sources(first, second, policy)?.map(|[first, second]| {
            let (numerator, denominator) = if first.denominator == second.denominator {
                (
                    bivariate_subtract(&first.numerator, &second.numerator),
                    first.denominator,
                )
            } else {
                (
                    bivariate_subtract(
                        &bivariate_multiply(&first.numerator, &second.denominator),
                        &bivariate_multiply(&second.numerator, &first.denominator),
                    ),
                    bivariate_multiply(&first.denominator, &second.denominator),
                )
            };
            PointFormSource2::new(first.source, numerator, denominator)
        }),
    )
}

/// Recovers a represented displacement when common-field cancellation makes
/// both differences constant. This never materializes the original coordinates
/// or substitutes an enclosure for a nonconstant selected value.
pub(super) fn common_point_constant_displacement(
    first: &CurvePoint2,
    second: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<(Real, Real)>>> {
    let mut values = [Real::zero(), Real::zero()];
    for (value, numerator) in values.iter_mut().zip([
        BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]),
    ]) {
        let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let difference = decided!(
            point_form_difference(
                PointFormSource2::new(first.clone(), numerator.clone(), one.clone()),
                PointFormSource2::new(second.clone(), numerator, one),
                policy,
            )?,
            Ok
        );
        let constant = |polynomial: &BivariatePolynomial| {
            polynomial
                .coefficients
                .iter()
                .enumerate()
                .all(|(i, row)| {
                    row.iter()
                        .enumerate()
                        .all(|(j, coefficient)| (i == 0 && j == 0) || coefficient.definitely_zero())
                })
                .then(|| {
                    polynomial
                        .coefficients
                        .first()
                        .and_then(|row| row.first())
                        .cloned()
                        .unwrap_or_else(Real::zero)
                })
        };
        let (Some(numerator), Some(denominator)) = (
            constant(&difference.numerator),
            constant(&difference.denominator),
        ) else {
            return Ok(Classification::Decided(None));
        };
        if let Classification::Uncertain(reason) =
            point_rational_denominator_sign(&difference.source, &difference.denominator, policy)?
        {
            return Ok(Classification::Uncertain(reason));
        }
        *value = (numerator / denominator)?;
    }
    let [x, y] = values;
    Ok(Classification::Decided(Some((x, y))))
}

/// Compares a linear projection before separating correlated point coordinates.
pub(super) fn common_point_linear_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    a: &Real,
    b: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    let numerator = BivariatePolynomial::new(vec![vec![Real::zero(), b.clone()], vec![a.clone()]]);
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let form = decided!(
        point_form_difference(
            PointFormSource2::new(first.clone(), numerator.clone(), one.clone()),
            PointFormSource2::new(second.clone(), numerator, one),
            policy,
        )?,
        Ok
    );
    Ok(
        point_rational_form_sign(&form.source, &form.numerator, &form.denominator, policy)?.map(
            |sign| match sign {
                RealSign::Negative => std::cmp::Ordering::Less,
                RealSign::Zero => std::cmp::Ordering::Equal,
                RealSign::Positive => std::cmp::Ordering::Greater,
            },
        ),
    )
}

/// Retains both coordinates of P-C in one shared query field. The caller
/// keeps the original point and center, including their denominator guards.
pub(super) fn common_point_displacement(
    point: &CurvePoint2,
    center: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<[PointFormSource2; 2]>> {
    let coordinate_difference = |numerator: BivariatePolynomial| {
        let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
        point_form_difference(
            PointFormSource2::new(point.clone(), numerator.clone(), one.clone()),
            PointFormSource2::new(center.clone(), numerator, one),
            policy,
        )
    };
    let dx = decided!(
        coordinate_difference(BivariatePolynomial::new(vec![
            vec![Real::zero()],
            vec![Real::one()],
        ]))?,
        Ok
    );
    let dy = decided!(
        coordinate_difference(BivariatePolynomial::new(vec![vec![
            Real::zero(),
            Real::one(),
        ]]))?,
        Ok
    );
    common_point_form_sources(dx, dy, policy)
}

/// Intersects a line with a fixed coordinate in the endpoints' shared field.
/// The caller owns the finite placement on the line's injective axis. Original
/// coordinate denominators remain guards even when division moves a factor
/// into a numerator.
pub(super) fn common_point_line_at_coordinate(
    start: &CurvePoint2,
    end: &CurvePoint2,
    axis: Axis2,
    coordinate: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<CurvePoint2>> {
    let [dx, dy] = decided!(common_point_displacement(end, start, policy)?, Ok);
    let (direction, other_direction, axis_polynomial, other_polynomial) = match axis {
        Axis2::X => (
            dx,
            dy,
            BivariatePolynomial::new(vec![vec![-coordinate], vec![Real::one()]]),
            BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]),
        ),
        Axis2::Y => (
            dy,
            dx,
            BivariatePolynomial::new(vec![vec![-coordinate, Real::one()]]),
            BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
        ),
    };
    match point_rational_form_sign(
        &direction.source,
        &direction.numerator,
        &direction.denominator,
        policy,
    )? {
        Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
        Classification::Decided(RealSign::Zero) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let axis_difference = decided!(
        point_form_source(start, &axis_polynomial, &one, policy)?,
        Ok
    );
    let [axis_difference, other_direction] = decided!(
        common_point_form_sources(axis_difference, other_direction, policy)?,
        Ok
    );
    let product = PointFormSource2::new(
        axis_difference.source,
        bivariate_multiply(&axis_difference.numerator, &other_direction.numerator),
        bivariate_multiply(&axis_difference.denominator, &other_direction.denominator),
    );
    let [product, direction] = decided!(common_point_form_sources(product, direction, policy)?, Ok);
    let quotient = PointFormSource2::new(
        product.source,
        bivariate_multiply(
            &bivariate_multiply(&product.numerator, &direction.denominator),
            &direction.denominator,
        ),
        bivariate_multiply(
            &bivariate_multiply(&product.denominator, &direction.numerator),
            &direction.denominator,
        ),
    );
    let other = decided!(
        point_form_difference(
            PointFormSource2::new(start.clone(), other_polynomial, one),
            quotient,
            policy,
        )?,
        Ok
    );
    let fixed = bivariate_scale(other.denominator.clone(), coordinate);
    let numerators = match axis {
        Axis2::X => [fixed, other.numerator],
        Axis2::Y => [other.numerator, fixed],
    };
    crate::ExactCurveError::classify_result(other.source.rational_image_with_policy(
        &crate::RationalMap2::new(numerators, other.denominator),
        policy,
    ))
}

/// A linear query of two already aligned field coordinates. Keep a shared
/// denominator instead of multiplying it into itself on every angular query.
pub(super) fn point_form_linear_combination(
    [x, y]: &[PointFormSource2; 2],
    a: &Real,
    b: &Real,
) -> PointFormSource2 {
    let (numerator, denominator) = if x.denominator == y.denominator {
        (
            bivariate_add(
                &bivariate_scale(x.numerator.clone(), a),
                &bivariate_scale(y.numerator.clone(), b),
            ),
            x.denominator.clone(),
        )
    } else {
        (
            bivariate_add(
                &bivariate_scale(bivariate_multiply(&x.numerator, &y.denominator), a),
                &bivariate_scale(bivariate_multiply(&y.numerator, &x.denominator), b),
            ),
            bivariate_multiply(&x.denominator, &y.denominator),
        )
    };
    PointFormSource2::new(x.source.clone(), numerator, denominator)
}

/// Multiply the aligned numerators and denominators, propagating a failed or undecided alignment.
fn point_form_product(
    first: PointFormSource2,
    second: PointFormSource2,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    Ok(
        common_point_form_sources(first, second, policy)?.map(|[first, second]| {
            PointFormSource2::new(
                first.source,
                bivariate_multiply(&first.numerator, &second.numerator),
                bivariate_multiply(&first.denominator, &second.denominator),
            )
        }),
    )
}

/// Form the two component products and align them before summing their rational forms.
/// An undecided product or alignment propagates to the dot product.
fn point_form_dot(
    first: &[PointFormSource2; 2],
    second: &[PointFormSource2; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    let mut products = Vec::with_capacity(2);
    for (first, second) in first.iter().zip(second) {
        match point_form_product(first.clone(), second.clone(), policy)? {
            Classification::Decided(product) => products.push(product),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    let [x, y] = products.try_into().expect("two vector components");
    Ok(common_point_form_sources(x, y, policy)?
        .map(|forms| point_form_linear_combination(&forms, &Real::one(), &Real::one())))
}

/// Given an incident point A, the second contact on direction D is
/// A - 2 ((A-C).D) D / (D.D). No new root or coordinate projection is needed.
/// The dot sign also gives tangency and the two opposite transverse signs.
pub(super) fn common_point_circle_second_line_contact(
    incident: &CurvePoint2,
    center: &CurvePoint2,
    start: &CurvePoint2,
    end: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<(CurvePoint2, RealSign)>> {
    let radial = decided!(common_point_displacement(incident, center, policy)?, Ok);
    let direction = decided!(common_point_displacement(end, start, policy)?, Ok);
    let norm = decided!(point_form_dot(&direction, &direction, policy)?, Ok);
    match point_rational_form_sign(&norm.source, &norm.numerator, &norm.denominator, policy)? {
        Classification::Decided(RealSign::Positive) => {}
        Classification::Decided(_) => {
            return Err(CurveError::Topology(
                "a circle contact line must have positive squared direction".into(),
            ));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    let dot = decided!(point_form_dot(&radial, &direction, policy)?, Ok);
    let sign =
        match point_rational_form_sign(&dot.source, &dot.numerator, &dot.denominator, policy)? {
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Decided((incident.clone(), RealSign::Zero)));
            }
            Classification::Decided(sign) => sign,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
    let [dot, norm] = decided!(common_point_form_sources(dot, norm, policy)?, Ok);
    // Division moves the norm denominator upstairs. Keep it as an original
    // nonzero guard as well, including after native replay of the final map.
    let scale = PointFormSource2::new(
        dot.source,
        bivariate_scale(
            bivariate_multiply(
                &bivariate_multiply(&dot.numerator, &norm.denominator),
                &norm.denominator,
            ),
            &Real::from(2),
        ),
        bivariate_multiply(
            &bivariate_multiply(&dot.denominator, &norm.numerator),
            &norm.denominator,
        ),
    );
    let coordinates = [
        BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
        BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]),
    ];
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let mut result = Vec::with_capacity(2);
    for (direction, coordinate) in direction.into_iter().zip(coordinates) {
        let delta = decided!(point_form_product(scale.clone(), direction, policy)?, Ok);
        match point_form_difference(
            PointFormSource2::new(incident.clone(), coordinate, one.clone()),
            delta,
            policy,
        )? {
            Classification::Decided(form) => result.push(form),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    let [x, y] = result.try_into().expect("two contact coordinates");
    let [x, y] = decided!(common_point_form_sources(x, y, policy)?, Ok);
    let (numerators, denominator) = if x.denominator == y.denominator {
        ([x.numerator, y.numerator], x.denominator)
    } else {
        (
            [
                bivariate_multiply(&x.numerator, &y.denominator),
                bivariate_multiply(&y.numerator, &x.denominator),
            ],
            bivariate_multiply(&x.denominator, &y.denominator),
        )
    };
    Ok(crate::ExactCurveError::classify_result(
        x.source
            .rational_image_with_policy(&crate::RationalMap2::new(numerators, denominator), policy),
    )?
    .map(|point| (point, sign)))
}

/// Signs |P-C|^2-r^2 in one certified common coordinate field. The squared
/// denominator is positive only after both original difference denominators
/// have been proved nonzero under the consuming policy.
pub(super) fn common_point_circle_residual_sign(
    point: &CurvePoint2,
    center: &CurvePoint2,
    radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    // A native circle contact already retains a compact common field. Use
    // that authority before constructing general query-pair coordinates.
    if let Some(sign) = decided!(
        crate::policy::optional_specialization(
            recursive_projective_point_evidence_circle_residual_sign(
                point,
                center,
                radius_squared,
                policy
            )?
        ),
        Ok
    ) {
        return Ok(Classification::Decided(sign));
    }
    let [dx, dy] = decided!(common_point_displacement(point, center, policy)?, Ok);
    for form in [&dx, &dy] {
        if let Classification::Uncertain(reason) =
            point_rational_denominator_sign(&form.source, &form.denominator, policy)?
        {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let (x, y, denominator) = if dx.denominator == dy.denominator {
        (dx.numerator, dy.numerator, dx.denominator)
    } else {
        (
            bivariate_multiply(&dx.numerator, &dy.denominator),
            bivariate_multiply(&dy.numerator, &dx.denominator),
            bivariate_multiply(&dx.denominator, &dy.denominator),
        )
    };
    let residual = bivariate_subtract(
        &bivariate_add(&bivariate_multiply(&x, &x), &bivariate_multiply(&y, &y)),
        &bivariate_scale(
            bivariate_multiply(&denominator, &denominator),
            radius_squared,
        ),
    );
    point_polynomial_sign(&dx.source, &residual, policy)
}

/// Signs the circle-pair discriminant in the centers' shared point field.
/// For q=|C2-C1|², real contacts require 4*q*r1²-(q+r1²-r2²)² >= 0.
/// Keep the original coordinate guards; clearing the final squared
/// denominator preserves the sign without materializing either center.
pub(super) fn common_point_circle_pair_discriminant_sign(
    first: &CurvePoint2,
    second: &CurvePoint2,
    first_radius_squared: &Real,
    second_radius_squared: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    let displacement = decided!(common_point_displacement(second, first, policy)?, Ok);
    for form in &displacement {
        if let Classification::Uncertain(reason) =
            point_rational_denominator_sign(&form.source, &form.denominator, policy)?
        {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let norm = decided!(point_form_dot(&displacement, &displacement, policy)?, Ok);
    let line = bivariate_add(
        &norm.numerator,
        &bivariate_scale(
            norm.denominator.clone(),
            &(first_radius_squared - second_radius_squared),
        ),
    );
    let discriminant = bivariate_subtract(
        &bivariate_scale(
            bivariate_multiply(&norm.numerator, &norm.denominator),
            &(Real::from(4) * first_radius_squared),
        ),
        &bivariate_multiply(&line, &line),
    );
    point_polynomial_sign(&norm.source, &discriminant, policy)
}

/// Signs the oriented area of three points in their retained common field.
/// Each original coordinate denominator remains a guard of the determinant.
pub(super) fn common_point_oriented_side(
    start: &CurvePoint2,
    end: &CurvePoint2,
    point: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<crate::classify::LineSide>> {
    // Preserve the original native field, including shared radicals and
    // compact scalar witnesses, before forming new query-pair coordinates.
    // General polynomial fields still use the source-bound fallback below.
    if let Some(side) = decided!(
        crate::policy::optional_specialization(recursive_projective_point_evidence_oriented_side(
            start, end, point, false, policy
        )?),
        Ok
    ) {
        return Ok(Classification::Decided(side));
    }
    let [ux, uy] = decided!(common_point_displacement(end, start, policy)?, Ok);
    let [vx, vy] = decided!(common_point_displacement(point, start, policy)?, Ok);
    let first = decided!(point_form_product(ux, vy, policy)?, Ok);
    let second = decided!(point_form_product(uy, vx, policy)?, Ok);
    let determinant = decided!(point_form_difference(first, second, policy)?, Ok);
    Ok(point_rational_form_sign(
        &determinant.source,
        &determinant.numerator,
        &determinant.denominator,
        policy,
    )?
    .map(|sign| match sign {
        RealSign::Negative => crate::classify::LineSide::Right,
        RealSign::Zero => crate::classify::LineSide::On,
        RealSign::Positive => crate::classify::LineSide::Left,
    }))
}

/// Reuses the original common field for Q=C+a(P-C)+b*J(P-C)+T.
/// This temporary rational map is only a query view; Q keeps its circle and
/// selected contact authority for reconstruction and native replay.
fn derived_circle_point_form(
    point: &BezierAlgebraicCuspChordDerivedPoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<PointFormSource2>>> {
    point.data.source.validate_policy(policy)?;
    let Some(source) = point.data.source.retained_point() else {
        return Ok(Classification::Decided(None));
    };
    if matches!(&source.0, CurvePointData2::AlgebraicCuspChordDerived(other) if Arc::ptr_eq(&point.data, &other.data))
    {
        return Ok(Classification::Decided(None));
    }
    let center = decided!(
        point
            .data
            .source
            .semicircle()
            .center_point_evidence(policy)?,
        Ok
    );
    let radial = decided!(common_point_displacement(&source, &center, policy)?, Ok);
    for form in &radial {
        if let Classification::Uncertain(reason) =
            point_rational_denominator_sign(&form.source, &form.denominator, policy)?
        {
            return Ok(Classification::Uncertain(reason));
        }
    }
    let displacement = [
        point_form_linear_combination(
            &radial,
            &point.data.radial_scale,
            &(-point.data.perpendicular_scale.clone()),
        ),
        point_form_linear_combination(
            &radial,
            &point.data.perpendicular_scale,
            &point.data.radial_scale,
        ),
    ];
    let mut coordinates = Vec::with_capacity(2);
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    for ((displacement, coordinate), translation) in displacement
        .into_iter()
        .zip([
            BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
            BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]),
        ])
        .zip([&point.data.translation_x, &point.data.translation_y])
    {
        let center_coordinate =
            decided!(point_form_source(&center, &coordinate, &one, policy)?, Ok);
        if let Classification::Uncertain(reason) = point_rational_denominator_sign(
            &center_coordinate.source,
            &center_coordinate.denominator,
            policy,
        )? {
            return Ok(Classification::Uncertain(reason));
        }
        let forms = decided!(
            common_point_form_sources(displacement, center_coordinate, policy)?,
            Ok
        );
        let mut coordinate = point_form_linear_combination(&forms, &Real::one(), &Real::one());
        coordinate.numerator = bivariate_add(
            &coordinate.numerator,
            &bivariate_scale(coordinate.denominator.clone(), translation),
        );
        coordinates.push(coordinate);
    }
    let [x, y] = coordinates
        .try_into()
        .expect("two affine-derived coordinates were constructed");
    let [x, y] = decided!(common_point_form_sources(x, y, policy)?, Ok);
    let (coordinates, common_denominator) = if x.denominator == y.denominator {
        ([x.numerator, y.numerator], x.denominator)
    } else {
        (
            [
                bivariate_multiply(&x.numerator, &y.denominator),
                bivariate_multiply(&y.numerator, &x.denominator),
            ],
            bivariate_multiply(&x.denominator, &y.denominator),
        )
    };
    if let Classification::Uncertain(reason) =
        point_rational_denominator_sign(&x.source, &common_denominator, policy)?
    {
        return Ok(Classification::Uncertain(reason));
    }
    Ok(crate::RationalMap2::new(coordinates, common_denominator)
        .pullback(numerator, denominator)
        .map(|(numerator, denominator)| {
            Some(PointFormSource2::new(x.source, numerator, denominator))
        }))
}

/// Pulls a query into its original coordinate field. The public form retains
/// its original operands/guards; this is not a replacement point definition.
pub(crate) fn point_form_source(
    source: &CurvePoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    PointSignScope::new(policy).form_source(source, numerator, denominator)
}

impl PointSignScope<'_> {
    /// Pulls a query back through every retained image in this one scope. Each
    /// image's original policy and guard are rechecked here, where the guard
    /// dispatch has already proved its ancestors; a fresh scope per ancestor
    /// would re-prove every remaining guard and is quadratic in image depth.
    fn form_source(
        &mut self,
        source: &CurvePoint2,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> CurveResult<Classification<PointFormSource2>> {
        let policy = self.policy;
        match &source.0 {
            CurvePointData2::RationalImage(image) => {
                if let Classification::Uncertain(reason) = image.validate_policy(policy) {
                    return Ok(Classification::Uncertain(reason));
                }
                if let Classification::Uncertain(reason) =
                    self.denominator_sign(&image.source, image.map.denominator())?
                {
                    return Ok(Classification::Uncertain(reason));
                }
                let (numerator, denominator) =
                    decided!(image.map.pullback(numerator, denominator), Ok);
                self.form_source(&image.source, &numerator, &denominator)
            }
            CurvePointData2::Polynomial(point) => Ok(point.source_query(numerator, denominator)),
            CurvePointData2::Algebraic(image) => {
                image.rational_query_source(numerator, denominator, policy)
            }
            CurvePointData2::Similarity(image) => {
                if let Classification::Uncertain(reason) = image.consume_policy(policy) {
                    return Ok(Classification::Uncertain(reason));
                }
                self.form_source(
                    &image.data.source,
                    &pullback(numerator, &image.data.transform),
                    &pullback(denominator, &image.data.transform),
                )
            }
            CurvePointData2::AlgebraicChordParallel(point)
                if let Some((tangent_x, tangent_y)) =
                    point.data.source.certified_unit_tangent() =>
            {
                if !policy.accepts_retained_policy(point.data.policy) {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                point.data.source.validate_policy(policy)?;
                let (x, y) = match point.data.direction {
                    BezierAlgebraicChordUnitDisplacement2::Tangent => (tangent_x, tangent_y),
                    BezierAlgebraicChordUnitDisplacement2::LeftNormal => (-tangent_y, tangent_x),
                };
                // This is a temporary query in the displaced point's original
                // field. Keep the procedural point and its source-normal relation
                // authoritative for composition and native replay.
                let transform = Similarity2::try_from_real_affine(
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    Real::one(),
                    x * &point.data.distance + &point.data.translation_x,
                    y * &point.data.distance + &point.data.translation_y,
                )?;
                self.form_source(
                    point.source_endpoint(),
                    &pullback(numerator, &transform),
                    &pullback(denominator, &transform),
                )
            }
            CurvePointData2::AlgebraicCuspChordDerived(point) => {
                match decided!(
                    crate::policy::optional_specialization(derived_circle_point_form(
                        point,
                        numerator,
                        denominator,
                        policy
                    )?),
                    Ok
                ) {
                    Some(form) => Ok(Classification::Decided(form)),
                    None => Ok(PointFormSource2::copy_from(source, numerator, denominator)),
                }
            }
            CurvePointData2::Endpoint(endpoint) => match endpoint.resolve(policy)? {
                Classification::Decided(Some(point)) => {
                    self.form_source(&point, numerator, denominator)
                }
                Classification::Decided(None) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            },
            _ => Ok(PointFormSource2::copy_from(source, numerator, denominator)),
        }
    }
}

/// Decide the sign of an original denominator at a retained point under the supplied policy.
/// A proved zero is a pole error, and an undecided guard retains its uncertainty.
pub(crate) fn point_rational_denominator_sign(
    source: &CurvePoint2,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    PointSignScope::new(policy).denominator_sign(source, denominator)
}

/// Classify the sign of a quotient at one point, sharing guard proofs for this call.
/// The original denominator must have a decided, nonzero sign before the numerator is used.
pub(crate) fn point_rational_form_sign(
    source: &CurvePoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    PointSignScope::new(policy).rational_sign(source, numerator, denominator)
}

/// Start a fresh sign query at a retained point under the supplied policy.
fn point_polynomial_sign(
    source: &CurvePoint2,
    polynomial: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<RealSign>> {
    PointSignScope::new(policy).polynomial_sign(source, polynomial)
}

/// A declined recursive chord-pair proof can use the selected field. Keep
/// the earlier reason if that representation cannot answer the query.
fn selected_after_recursive<T>(
    recursive: Classification<T>,
    selected: impl FnOnce() -> CurveResult<Classification<T>>,
) -> CurveResult<Classification<T>> {
    if recursive.is_decided() || recursive.is_resource_failure() {
        return Ok(recursive);
    }
    match selected()? {
        Classification::Uncertain(UncertaintyReason::Unsupported) => Ok(recursive),
        result => Ok(result),
    }
}

/// Successful signs belong to one query and one policy. Owned immutable points
/// keep storage identities alive; exact polynomial structure completes the key.
/// Distinct storage never proves inequality. No failure or exhausted attempt is
/// retained, and dropping the scope releases every entry. Retention follows the
/// visited query graph, not a fixed heap-byte or total-work bound.
struct PointSignScope<'a> {
    /// Decision policy shared by this query and its recursive guard checks.
    policy: &'a CurveContext,
    /// Enabled once this query encounters a rational image with repeated guard dependencies.
    memoize: bool,
    /// Decided signs with owned source points and exact polynomial keys.
    decided: Vec<(CurvePoint2, BivariatePolynomial, RealSign)>,
}

impl<'a> PointSignScope<'a> {
    /// Start with empty proof storage. A rational-image query enables reuse on demand.
    fn new(policy: &'a CurveContext) -> Self {
        Self {
            policy,
            memoize: false,
            decided: Vec::new(),
        }
    }

    /// Propagate an undecided guard and reject a proved zero denominator.
    fn denominator_sign(
        &mut self,
        source: &CurvePoint2,
        denominator: &BivariatePolynomial,
    ) -> CurveResult<Classification<RealSign>> {
        match self.polynomial_sign(source, denominator)? {
            Classification::Decided(RealSign::Zero) => {
                Err(CurveError::ZeroRationalPointDenominator)
            }
            sign => Ok(sign),
        }
    }

    /// Validate the denominator first and combine its sign with the numerator sign.
    fn rational_sign(
        &mut self,
        source: &CurvePoint2,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> CurveResult<Classification<RealSign>> {
        let denominator = decided!(self.denominator_sign(source, denominator)?, Ok);
        Ok(self
            .polynomial_sign(source, numerator)?
            .map(|sign| product_sign(sign, denominator)))
    }

    /// Reuse a decided sign for the same storage and polynomial within this policy.
    /// Check the work budget before lookup and again before recording a new decision.
    fn polynomial_sign(
        &mut self,
        source: &CurvePoint2,
        polynomial: &BivariatePolynomial,
    ) -> CurveResult<Classification<RealSign>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        // Ordinary leaf queries allocate no memo. A retained rational image
        // introduces the repeated guard/numerator/denominator dependencies.
        self.memoize |= matches!(&source.0, CurvePointData2::RationalImage(_));
        if self.memoize
            && let Some((_, _, sign)) = self
                .decided
                .iter()
                .find(|(point, query, _)| point.shares_storage(source) && query == polynomial)
        {
            return Ok(Classification::Decided(*sign));
        }
        let result = self.dispatch(source, polynomial)?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Ok(Classification::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if self.memoize
            && let Classification::Decided(sign) = &result
        {
            let key = decided!(crate::storage::copy_bivariate(polynomial), Ok);
            decided!(
                crate::storage::push(&mut self.decided, (source.clone(), key, *sign)),
                Ok
            );
        }
        Ok(result)
    }

    /// Evaluate a polynomial in the point’s representation. Rational images validate
    /// the retained guard before pulling back the query. The trace counts each dispatch
    /// on entry, including one that ultimately returns uncertainty or an error.
    fn dispatch(
        &mut self,
        source: &CurvePoint2,
        polynomial: &BivariatePolynomial,
    ) -> CurveResult<Classification<RealSign>> {
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record("hypercurve", "point-polynomial-sign", "dispatch");
        let policy = self.policy;
        match &source.0 {
            CurvePointData2::RationalImage(image) => {
                let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
                if let Classification::Uncertain(reason) = image.validate_policy(policy) {
                    return Ok(Classification::Uncertain(reason));
                }
                // The guard, pulled-back numerator and denominator share one
                // sign scope; validating just the guard still duplicates recursion.
                if let Classification::Uncertain(reason) =
                    self.denominator_sign(&image.source, image.map.denominator())?
                {
                    return Ok(Classification::Uncertain(reason));
                }
                let (numerator, denominator) = decided!(image.map.pullback(polynomial, &one), Ok);
                self.rational_sign(&image.source, &numerator, &denominator)
            }
            CurvePointData2::Exact(point) => Ok(real_sign(
                &bivariate_evaluate_exact(polynomial, point.x(), point.y()),
                policy,
            )
            .map_or(
                Classification::Uncertain(UncertaintyReason::Predicate),
                Classification::Decided,
            )),
            CurvePointData2::Polynomial(point) => point.polynomial_sign(polynomial, policy),
            CurvePointData2::AlgebraicChordPair(point) if point.uses_selected_field() => {
                let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
                let recursive = match recursive_rational_value(source, polynomial, &one, policy)? {
                    Classification::Decided(Some(value)) => value.numerator.sign(policy)?,
                    Classification::Decided(None) => {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                };
                selected_after_recursive(recursive, || {
                    crate::selected_field::finish(|| {
                        let values = point.selected_field_values(policy)?;
                        crate::selected_field::decided(
                            crate::selected_field::bivariate(polynomial, &values)?.sign(policy)?,
                        )
                    })
                })
            }
            CurvePointData2::AlgebraicChordParallel(point) if point.uses_selected_field() => {
                crate::selected_field::finish(|| {
                    let values = point.selected_field_values(policy)?;
                    crate::selected_field::decided(
                        crate::selected_field::bivariate(polynomial, &values)?.sign(policy)?,
                    )
                })
            }
            CurvePointData2::Endpoint(endpoint) => match endpoint.resolve(policy)? {
                Classification::Decided(Some(point)) => self.polynomial_sign(&point, polynomial),
                Classification::Decided(None) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            },
            CurvePointData2::Similarity(image) => {
                if let Classification::Uncertain(reason) = image.consume_policy(policy) {
                    return Ok(Classification::Uncertain(reason));
                }
                self.polynomial_sign(
                    &image.data.source,
                    &pullback(polynomial, &image.data.transform),
                )
            }
            _ => {
                let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
                match recursive_rational_value(source, polynomial, &one, policy)? {
                    Classification::Decided(Some(value)) => value.numerator.sign(policy),
                    Classification::Decided(None) => {
                        Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                    }
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                }
            }
        }
    }
}

/// Substitute both coordinates of the similarity into the polynomial so the
/// transformed query can be evaluated on the original joint point.
fn pullback(polynomial: &BivariatePolynomial, transform: &Similarity2) -> BivariatePolynomial {
    let (a, b, c, d, x, y) = transform.affine_components();
    bivariate_compose(
        polynomial,
        &BivariatePolynomial::new(vec![vec![x.clone(), b.clone()], vec![a.clone()]]),
        &BivariatePolynomial::new(vec![vec![y.clone(), d.clone()], vec![c.clone()]]),
    )
}

/// Construct a scalar parameter for the guarded quotient in one policy scope.
/// A zero denominator is an error. Unresolved guard or representation decisions propagate.
pub(crate) fn point_rational_form_parameter(
    source: &CurvePoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameter2>> {
    PointSignScope::new(policy).rational_form_parameter(source, numerator, denominator)
}

impl PointSignScope<'_> {
    /// Converts a rational query to a parameter in this one scope, so each
    /// ancestor guard and pulled-back denominator is proved once.
    fn rational_form_parameter(
        &mut self,
        source: &CurvePoint2,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> CurveResult<Classification<CurveParameter2>> {
        let policy = self.policy;
        let sign = decided!(self.denominator_sign(source, denominator)?, Ok);
        match &source.0 {
            CurvePointData2::RationalImage(image) => {
                // The image's original guard is rechecked in this scope, where
                // the denominator dispatch above has already proved it; a fresh
                // scope per ancestor would re-prove every remaining guard.
                if let Classification::Uncertain(reason) = image.validate_policy(policy) {
                    return Ok(Classification::Uncertain(reason));
                }
                if let Classification::Uncertain(reason) =
                    self.denominator_sign(&image.source, image.map.denominator())?
                {
                    return Ok(Classification::Uncertain(reason));
                }
                let (numerator, denominator) =
                    decided!(image.map.pullback(numerator, denominator), Ok);
                self.rational_form_parameter(&image.source, &numerator, &denominator)
            }
            CurvePointData2::Exact(point) => Ok(Classification::Decided(
                (bivariate_evaluate_exact(numerator, point.x(), point.y())
                    / bivariate_evaluate_exact(denominator, point.x(), point.y()))?
                .into(),
            )),
            CurvePointData2::Polynomial(point) => {
                point.rational_parameter(numerator, denominator, policy)
            }
            CurvePointData2::AlgebraicChordPair(point) if point.uses_selected_field() => {
                let recursive = recursive_rational_form_parameter(
                    source,
                    numerator,
                    denominator,
                    sign,
                    policy,
                )?;
                selected_after_recursive(recursive, || {
                    crate::selected_field::finish(|| {
                        let value = crate::selected_field::query(
                            [numerator, denominator],
                            &point.selected_field_values(policy)?,
                            policy,
                        )?;
                        let query = crate::selected_field::decided(PointFormSource2::copy_from(
                            source,
                            numerator,
                            denominator,
                        ))?;
                        Ok(CurveParameter2::from_polynomial_query(
                            crate::selected_query_scalar::SelectedQueryScalar2::new(
                                query, value, policy,
                            )?,
                        ))
                    })
                })
            }
            CurvePointData2::AlgebraicChordParallel(point) if point.uses_selected_field() => {
                crate::selected_field::finish(|| {
                    let value = crate::selected_field::query(
                        [numerator, denominator],
                        &point.selected_field_values(policy)?,
                        policy,
                    )?;
                    let query = crate::selected_field::decided(PointFormSource2::copy_from(
                        source,
                        numerator,
                        denominator,
                    ))?;
                    Ok(CurveParameter2::from_polynomial_query(
                        crate::selected_query_scalar::SelectedQueryScalar2::new(
                            query, value, policy,
                        )?,
                    ))
                })
            }
            CurvePointData2::Endpoint(endpoint) => match endpoint.resolve(policy)? {
                Classification::Decided(Some(point)) => {
                    self.rational_form_parameter(&point, numerator, denominator)
                }
                Classification::Decided(None) => {
                    Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
                }
                Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
            },
            CurvePointData2::Similarity(image) => {
                if let Classification::Uncertain(reason) = image.consume_policy(policy) {
                    return Ok(Classification::Uncertain(reason));
                }
                self.rational_form_parameter(
                    &image.data.source,
                    &pullback(numerator, &image.data.transform),
                    &pullback(denominator, &image.data.transform),
                )
            }
            _ => recursive_rational_form_parameter(source, numerator, denominator, sign, policy),
        }
    }
}

/// Convert a recursive-field quotient to a parameter using the denominator
/// sign established by the caller. A negative sign requires negating both
/// components before positive-denominator admission.
fn recursive_rational_form_parameter(
    source: &CurvePoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    sign: RealSign,
    policy: &CurveContext,
) -> CurveResult<Classification<CurveParameter2>> {
    let mut value = match recursive_rational_value(source, numerator, denominator, policy)? {
        Classification::Decided(Some(value)) => value,
        Classification::Decided(None) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    if sign == RealSign::Negative {
        let numerator = decided!(
            Classification::from(value.numerator.scale(&Real::from(-1))),
            Ok
        );
        let denominator = decided!(
            Classification::from(value.denominator.scale(&Real::from(-1))),
            Ok
        );
        value = RecursiveQuadraticProjectiveScalar {
            numerator,
            denominator,
        };
    }
    Ok(BezierRecursiveProjectiveParameter2::new(value, policy)?
        .map(CurveParameter2::from_recursive_projective))
}

/// Evaluate both polynomials on one retained point at a common homogeneous
/// degree. Its positive coordinate weight makes the common scaling positive.
/// The returned numerator and denominator are raw values. Callers publishing
/// a finite quotient must establish the sign of the evaluated denominator.
/// Missing recursive evidence or unavailable evaluation can return decided
/// absence. An undecided source or coordinate-weight sign retains its reason.
pub(super) fn recursive_rational_value(
    source: &CurvePoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<RecursiveQuadraticProjectiveScalar>>> {
    let points = match recursive_projective_evidence_points(&[source], policy)? {
        Classification::Decided(Some(points)) => points,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let point = match positive_recursive_projective_point(
        points.into_iter().next().expect("one source point"),
    )? {
        Classification::Decided(point) => point,
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    let degree = [numerator, denominator]
        .into_iter()
        .flat_map(|p| {
            p.coefficients.iter().enumerate().flat_map(|(i, row)| {
                row.iter()
                    .enumerate()
                    .filter(|(_, c)| !c.definitely_zero())
                    .map(move |(j, _)| i.checked_add(j))
            })
        })
        .collect::<Option<Vec<_>>>()
        .and_then(|degrees| degrees.into_iter().max().or(Some(0)));
    let Some(degree) = degree else {
        return Ok(Classification::Decided(None));
    };
    let evaluate = |p| {
        evaluate_bivariate_homogeneous_polynomial(p, &point.x, &point.y, &point.denominator, degree)
    };
    Ok(optional_recursive_image(evaluate(numerator).and_then(
        |numerator| {
            evaluate(denominator).map(|denominator| RecursiveQuadraticProjectiveScalar {
                numerator,
                denominator,
            })
        },
    )))
}

#[cfg(test)]
mod tests {
    //! A query-local proof needs a complete key and a slot before it can be reused.
    use super::*;
    use crate::test_support::{bivariate, point};

    /// After field alignment both axes and their individual unit weights
    /// must survive. No coordinate may escape if the other cannot be built.
    #[test]
    fn joint_coordinate_query_grids() {
        use crate::storage::interrupt_workspace_for;
        let source = crate::test_support::cube_root_half_point();
        let build = || coordinate_queries(source.clone());
        for (len, skip) in [(1, 0), (2, 0), (1, 1), (1, 2)] {
            assert!(matches!(
                interrupt_workspace_for::<Vec<Real>, _>(len, skip, None, build),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            ));
        }
        crate::test_support::after_denial(|| {
            assert!(matches!(
                build(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ))
        });
        let [x, y] = crate::test_support::decided(build());
        for query in [&x, &y] {
            assert!(source.shares_storage(&query.source));
            assert_eq!(query.denominator, bivariate(&[&[1]]));
        }
        assert_eq!(x.numerator, bivariate(&[&[0], &[1]]));
        assert_eq!(y.numerator, bivariate(&[&[0, 1]]));
    }

    /// A failed insertion must not turn the next lookup into a hit on a partial key.
    #[test]
    fn refused_sign_memo_does_not_publish_a_decision() {
        let source = CurvePoint2::from(point(1, 2));
        let polynomial = bivariate(&[&[-1, 0, 1], &[], &[1]]);
        for (n, skip) in [(3, 0), (3, 1), (1, 1)] {
            let mut scope = PointSignScope::new(&CurveContext::STRICT);
            scope.memoize = true;
            let result = crate::storage::with_refused_workspace(n, skip, || {
                scope.polynomial_sign(&source, &polynomial)
            });
            assert_eq!(
                result.unwrap(),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
            assert!(scope.decided.is_empty());
            for _ in 0..2 {
                assert_eq!(
                    scope.polynomial_sign(&source, &polynomial).unwrap(),
                    Classification::Decided(RealSign::Positive)
                );
                assert_eq!(scope.decided.len(), 1);
                assert_eq!(scope.decided[0].1, polynomial);
            }
        }
    }

    /// Only ordinary declines can request another proof. A missing second
    /// representation must not erase the original predicate uncertainty.
    #[test]
    fn chord_pair_fallback_stops_at_resource_failure() {
        use Classification::{Decided, Uncertain};
        use UncertaintyReason::{BudgetExhausted, Predicate, StorageUnavailable, Unsupported};
        for terminal in [
            Decided(true),
            Uncertain(BudgetExhausted),
            Uncertain(StorageUnavailable),
        ] {
            assert_eq!(
                selected_after_recursive(terminal, || panic!("retried {terminal:?}")).unwrap(),
                terminal
            );
        }
        for (second, expected) in [
            (Decided(false), Decided(false)),
            (Uncertain(StorageUnavailable), Uncertain(StorageUnavailable)),
            (Uncertain(Unsupported), Uncertain(Predicate)),
        ] {
            assert_eq!(
                selected_after_recursive(Uncertain(Predicate), || Ok(second)).unwrap(),
                expected
            );
        }
    }
}
