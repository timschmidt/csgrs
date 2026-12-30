//! Evaluate rational queries in the original joint point field.
//!
//! Alignment and similarity pullback preserve denominator guards. Failure
//! to reserve a coefficient row or grid blocks that construction. Scalar
//! payloads, shared point owners and nested solvers have separate costs.

use super::*;
use crate::storage::{affine_grid, coordinate_grid, copy_bivariate, first_variable};
use hypersolve::bivariate_arithmetic::{bivariate_compose, bivariate_scale};

mod arithmetic;
pub(super) use arithmetic::point_form_linear_combination;
use arithmetic::{
    common_coordinates, guarded_quotient, point_form_difference, point_form_dot,
    point_form_product, projection_difference,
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
        CurvePointData2::Endpoint(endpoint) => match endpoint.fragment() {
            crate::BezierSplitFragment2::AlgebraicChord(chord) => {
                point_retains_joint_field(if endpoint.is_start() {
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
    let one = decided!(first_variable(&[Real::one()]));
    let x = decided!(coordinate_grid(crate::Axis2::X));
    let weight = decided!(copy_bivariate(&one));
    let y = decided!(coordinate_grid(crate::Axis2::Y));
    crate::policy::decided_after_work([
        PointFormSource2::new(source.clone(), x, weight),
        PointFormSource2::new(source, y, one),
    ])
}

/// Express both queries over one point without deciding their signs.
/// Even an identity shortcut requires available work. Returning the
/// original recipes leaves guard and policy checks to their consumer.
/// Keep both original operands for subsequent replay.
pub(crate) fn common_point_form_sources(
    first: PointFormSource2,
    second: PointFormSource2,
    policy: &CurveContext,
) -> CurveResult<Classification<[PointFormSource2; 2]>> {
    decided!(crate::policy::poll_work(), Ok);
    if first.same_source(&second) {
        return Ok(crate::policy::decided_after_work([first, second]));
    }
    align_distinct_form_sources([first, second], policy)
}

/// Pull structurally distinct sources back in one sign scope. Keep the
/// originals for the joint-field fallback without cloning either grid.
pub(crate) fn align_distinct_form_sources(
    original: [PointFormSource2; 2],
    policy: &CurveContext,
) -> CurveResult<Classification<[PointFormSource2; 2]>> {
    crate::policy::classify_result_with_work(|| align_in_scope(original, policy))
}

/// Try coordinate pullback before joining fields. A constant can use
/// the other source only when both its numerator and guard are constant.
/// Consume the departing selection before replacing it, since evaluating
/// the aligned form will check only the surviving point. An equality
/// proof can avoid a join. A resource failure stops the operation.
fn align_in_scope(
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
        decided!(first.source.validate_image(policy)?, Ok);
        first.source = second.source.clone();
    } else if constant(&second.numerator) && constant(&second.denominator) {
        decided!(second.source.validate_image(policy)?, Ok);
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

/// Recovers a represented displacement when common-field cancellation makes
/// both differences constant. This never materializes the original coordinates
/// or substitutes an enclosure for a nonconstant selected value.
pub(super) fn common_point_constant_displacement(
    first: &CurvePoint2,
    second: &CurvePoint2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<(Real, Real)>>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let mut values = [Real::zero(), Real::zero()];
    for (value, axis) in values.iter_mut().zip([Axis2::X, Axis2::Y]) {
        let numerator = decided!(coordinate_grid(axis), Ok);
        let difference = decided!(projection_difference(first, second, numerator, policy)?, Ok);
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

/// Compare ax + by on two correlated points. Keep the first projection's
/// denominator guard and the second's even if subtraction yields zero.
/// A refused coefficient row prevents a decision.
pub(super) fn common_point_linear_order(
    first: &CurvePoint2,
    second: &CurvePoint2,
    a: &Real,
    b: &Real,
    policy: &CurveContext,
) -> CurveResult<Classification<std::cmp::Ordering>> {
    decided!(crate::policy::decided_after_work(()), Ok);
    let numerator = decided!(affine_grid(a, b, &Real::zero()), Ok);
    let form = decided!(projection_difference(first, second, numerator, policy)?, Ok);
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
    decided!(crate::policy::decided_after_work(()), Ok);
    let dx = decided!(
        projection_difference(
            point,
            center,
            decided!(coordinate_grid(Axis2::X), Ok),
            policy
        )?,
        Ok
    );
    let dy = decided!(
        projection_difference(
            point,
            center,
            decided!(coordinate_grid(Axis2::Y), Ok),
            policy
        )?,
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
    let powers = [-coordinate, Real::one()];
    let (direction, other_direction, axis_polynomial, other_polynomial) = match axis {
        Axis2::X => (
            dx,
            dy,
            decided!(first_variable(&powers), Ok),
            decided!(coordinate_grid(Axis2::Y), Ok),
        ),
        Axis2::Y => (
            dy,
            dx,
            decided!(
                crate::storage::bivariate_rows(std::iter::once(powers.as_slice())),
                Ok
            ),
            decided!(coordinate_grid(Axis2::X), Ok),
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
    let one = decided!(first_variable(&[Real::one()]), Ok);
    let axis_difference = decided!(
        point_form_source(start, &axis_polynomial, &one, policy)?,
        Ok
    );
    let product = decided!(
        point_form_product(axis_difference, other_direction, policy)?,
        Ok
    );
    let [product, direction] = decided!(common_point_form_sources(product, direction, policy)?, Ok);
    let quotient = decided!(guarded_quotient(product, direction), Ok);
    let other = decided!(
        point_form_difference(
            PointFormSource2::new(start.clone(), other_polynomial, one),
            quotient,
            policy,
        )?,
        Ok
    );
    let fixed = bivariate_scale(decided!(copy_bivariate(&other.denominator), Ok), coordinate);
    let numerators = match axis {
        Axis2::X => [fixed, other.numerator],
        Axis2::Y => [other.numerator, fixed],
    };
    crate::ExactCurveError::classify_result(other.source.rational_image_with_policy(
        &crate::RationalMap2::new(numerators, other.denominator),
        policy,
    ))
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
    let mut scale = decided!(guarded_quotient(dot, norm), Ok);
    scale.numerator = bivariate_scale(scale.numerator, &Real::from(2));
    let [dx, dy] = direction;
    let [x, y] = decided!(coordinate_queries(incident.clone()), Ok);
    let x_delta = decided!(
        point_form_product(decided!(scale.checked_copy(), Ok), dx, policy)?,
        Ok
    );
    let x = decided!(point_form_difference(x, x_delta, policy)?, Ok);
    let y_delta = decided!(point_form_product(scale, dy, policy)?, Ok);
    let y = decided!(point_form_difference(y, y_delta, policy)?, Ok);
    let [x, y] = decided!(common_point_form_sources(x, y, policy)?, Ok);
    let (source, numerators, denominator) = decided!(common_coordinates(x, y), Ok);
    Ok(crate::ExactCurveError::classify_result(
        source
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
    let (source, [x, y], denominator) = decided!(common_coordinates(dx, dy), Ok);
    let x2 = decided!(coefficient_storage(x.product(&x)), Ok);
    let y2 = decided!(coefficient_storage(y.product(&y)), Ok);
    let sum = decided!(coefficient_storage(x2.sum(&y2)), Ok);
    let weight = decided!(coefficient_storage(denominator.product(&denominator)), Ok);
    let residual = decided!(
        coefficient_storage(sum.difference(&bivariate_scale(weight, radius_squared))),
        Ok
    );
    point_polynomial_sign(&source, &residual, policy)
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
    let shift = bivariate_scale(
        decided!(copy_bivariate(&norm.denominator), Ok),
        &(first_radius_squared - second_radius_squared),
    );
    let line = decided!(coefficient_storage(norm.numerator.sum(&shift)), Ok);
    let scaled_norm = bivariate_scale(
        decided!(
            coefficient_storage(norm.numerator.product(&norm.denominator)),
            Ok
        ),
        &(Real::from(4) * first_radius_squared),
    );
    let square = decided!(coefficient_storage(line.product(&line)), Ok);
    let discriminant = decided!(coefficient_storage(scaled_norm.difference(&square)), Ok);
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

/// After the caller admits the selection, reuse its common field
/// for Q=C+a(P-C)+b*J(P-C)+T.
/// This temporary rational map is only a query view; Q keeps its circle and
/// selected contact authority for reconstruction and native replay.
fn derived_circle_point_form(
    point: &BezierAlgebraicCuspChordDerivedPoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<PointFormSource2>>> {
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
    let dx = decided!(
        point_form_linear_combination(
            &radial,
            &point.data.radial_scale,
            &(-point.data.perpendicular_scale.clone())
        ),
        Ok
    );
    let dy = decided!(
        point_form_linear_combination(
            &radial,
            &point.data.perpendicular_scale,
            &point.data.radial_scale
        ),
        Ok
    );
    let one = decided!(first_variable(&[Real::one()]), Ok);
    let translated =
        |displacement, axis, translation: &Real| -> CurveResult<Classification<PointFormSource2>> {
            let coordinate = decided!(coordinate_grid(axis), Ok);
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
            let mut coordinate = decided!(
                point_form_linear_combination(&forms, &Real::one(), &Real::one()),
                Ok
            );
            let offset = bivariate_scale(
                decided!(copy_bivariate(&coordinate.denominator), Ok),
                translation,
            );
            coordinate.numerator =
                decided!(coefficient_storage(coordinate.numerator.sum(&offset)), Ok);
            Ok(crate::policy::decided_after_work(coordinate))
        };
    let x = decided!(translated(dx, Axis2::X, &point.data.translation_x)?, Ok);
    let y = decided!(translated(dy, Axis2::Y, &point.data.translation_y)?, Ok);
    let [x, y] = decided!(common_point_form_sources(x, y, policy)?, Ok);
    let (source, coordinates, common_denominator) = decided!(common_coordinates(x, y), Ok);
    if let Classification::Uncertain(reason) =
        point_rational_denominator_sign(&source, &common_denominator, policy)?
    {
        return Ok(Classification::Uncertain(reason));
    }
    Ok(crate::RationalMap2::new(coordinates, common_denominator)
        .pullback(numerator, denominator)
        .map(|(numerator, denominator)| {
            Some(PointFormSource2::new(source, numerator, denominator))
        }))
}

/// Pulls a query into its original coordinate field. The public form retains
/// its original operands and guards. Eliminating a displacement or a circle
/// selection still consumes its retained policy, even for a constant projection.
pub(crate) fn point_form_source(
    source: &CurvePoint2,
    numerator: &BivariatePolynomial,
    denominator: &BivariatePolynomial,
    policy: &CurveContext,
) -> CurveResult<Classification<PointFormSource2>> {
    crate::policy::classify_result_with_work(|| {
        PointSignScope::new(policy).form_source(source, numerator, denominator)
    })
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
                    &decided!(pullback(numerator, &image.data.transform), Ok),
                    &decided!(pullback(denominator, &image.data.transform), Ok),
                )
            }
            CurvePointData2::AlgebraicChordParallel(point)
                if let Some((tangent_x, tangent_y)) =
                    point.data.source.certified_unit_tangent() =>
            {
                if !point.accepts_policy(policy) {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                point.data.source.validate_policy(policy)?;
                decided!(point.consume_policy(policy), Ok);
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
                    &decided!(pullback(numerator, &transform), Ok),
                    &decided!(pullback(denominator, &transform), Ok),
                )
            }
            CurvePointData2::AlgebraicCuspChordDerived(point) => {
                // Admit the cut before trying the optional coordinate map.
                // A fallback to the original point still depends on this selection.
                point.data.source.validate_policy(policy)?;
                decided!(point.consume_policy(policy), Ok);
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
    /// Check work before lookup, after dispatch and after reserving both
    /// the key and its slot. Cancellation during either allocation drops
    /// the key without adding a decision to this scope.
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
            decided!(crate::storage::reserve_for_append(&mut self.decided, 1), Ok);
            decided!(crate::policy::poll_work(), Ok);
            self.decided.push((source.clone(), key, *sign));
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
                let one = decided!(first_variable(&[Real::one()]), Ok);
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
                let one = decided!(first_variable(&[Real::one()]), Ok);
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
                    &decided!(pullback(polynomial, &image.data.transform), Ok),
                )
            }
            _ => {
                let one = decided!(first_variable(&[Real::one()]), Ok);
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
/// Return a refused map or Horner grid as storage uncertainty.
fn pullback(
    polynomial: &BivariatePolynomial,
    transform: &Similarity2,
) -> Classification<BivariatePolynomial> {
    let (a, b, c, d, x, y) = transform.affine_components();
    let first = decided!(affine_grid(a, b, x));
    let second = decided!(affine_grid(c, d, y));
    crate::policy::classification_after_work(coefficient_storage(bivariate_compose(
        polynomial, &first, &second,
    )))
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
                    &decided!(pullback(numerator, &image.data.transform), Ok),
                    &decided!(pullback(denominator, &image.data.transform), Ok),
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
/// Missing recursive evidence or unsupported evaluation can return decided
/// absence. Keep the original blocker for denied work, unrepresentable
/// power indices, refused power tables or an undecided weight sign.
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
    let degree = decided!(
        crate::rational_map::common_homogeneous_degree(&[numerator, denominator]),
        Ok
    );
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

    /// At (1,2), x² + y² − 1 is positive. Cancellation while copying
    /// its key or growing the sign table must leave no reusable proof.
    #[test]
    fn cancelled_sign_memo() {
        use crate::storage::{interrupt_growth, interrupt_workspace_for};
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };

        let source = CurvePoint2::from(point(1, 2));
        let polynomial = bivariate(&[&[-1, 0, 1], &[], &[1]]);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for growth in [true, false] {
                let mut scope = PointSignScope::new(&policy);
                scope.memoize = true;
                let token = CancellationToken::new();
                let attempt = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                    let sign = || scope.polynomial_sign(&source, &polynomial);
                    let cancel = Some(token.clone());
                    let result = if growth {
                        interrupt_growth::<(CurvePoint2, BivariatePolynomial, RealSign), _>(
                            0, cancel, sign,
                        )
                    } else {
                        interrupt_workspace_for::<Real, _>(3, 0, cancel, sign)
                    };
                    assert_eq!(
                        result.unwrap(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    );
                });
                assert_eq!(attempt.result.unwrap_err().kind(), WorkKind::Cancellation);
                assert!(scope.decided.is_empty());
                for products in [3, 0] {
                    let sign = crate::test_support::check_rational_dispatch((0, products), || {
                        scope.polynomial_sign(&source, &polynomial)
                    });
                    assert_eq!(sign.unwrap(), Classification::Decided(RealSign::Positive));
                    assert_eq!(scope.decided.len(), 1);
                }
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

#[cfg(test)]
mod grid_tests;
