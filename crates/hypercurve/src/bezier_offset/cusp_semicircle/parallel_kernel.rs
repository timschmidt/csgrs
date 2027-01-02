//! Selected circle/parallel systems and their exact intersections.

use super::*;
use crate::policy::{classification_after_work, optional_predicate, optional_specialization};

/// Reduce the rational term before its branch coefficient. Either
/// failure stops assembly of the selected circle system.
fn reduce_radical_coefficients(
    reduce: impl Fn(TrivariatePolynomial) -> Classification<TrivariatePolynomial>,
    expression: SquareRootExpression<TrivariatePolynomial>,
) -> Classification<SquareRootExpression<TrivariatePolynomial>> {
    Classification::Decided(SquareRootExpression {
        rational: decided!(reduce(expression.rational)),
        radical: decided!(reduce(expression.radical)),
    })
}

impl BezierAlgebraicCuspSemicircle2 {
    /// Builds the exact three-root equations for a pair-radial circle against
    /// one rational Bezier.  The original circle-pair square root remains the
    /// only radical; the target parameter is a third independent selected
    /// axis and its point image stays on the target curve.
    /// A refused selected-axis reduction stops before any system is returned.
    pub(in crate::bezier_offset) fn selected_radial_rational_system(
        &self,
        other: &RationalBezier2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSelectedRadialCircleRationalSystem2>> {
        let frame = decided!(self.selected_radial_frame_system(policy)?, Ok);
        let target_weight_sign = match other.denominator_sign(range) {
            Classification::Decided(sign @ (RealSign::Positive | RealSign::Negative)) => sign,
            Classification::Decided(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "a finite pair-radial rational candidate had a zero denominator".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let target = other.homogeneous_power_basis()?;
        let target_scale = if target_weight_sign == RealSign::Negative {
            Real::from(-1_i8)
        } else {
            Real::one()
        };
        let target_x = polynomial_scale(&target.x_numerator, &target_scale);
        let target_y = polynomial_scale(&target.y_numerator, &target_scale);
        let target_weight = polynomial_scale(&target.weight, &target_scale);
        let target_tangent_x = polynomial_quotient_derivative_numerator(&target_x, &target_weight)?;
        let target_tangent_y = polynomial_quotient_derivative_numerator(&target_y, &target_weight)?;

        let radial_distance = self.radial_distance().clone();
        let BezierSelectedRadialCircleFrameSystem2 {
            pair_map,
            canonical_pair_field: _,
            branch,
            discriminant,
            denominator: contact_denominator,
            center_x,
            center_y,
            radial_x,
            radial_y,
            normal_denominator,
        } = frame;
        let Some([first_cusp_parameter, second_cusp_parameter]) =
            pair_map.compact_source_parameters()
        else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let first_cusp_parameter = first_cusp_parameter.clone();
        let second_cusp_parameter = second_cusp_parameter.clone();
        let system = (|| {
            let axis = |coefficients: &[Real], axis| {
                TrivariatePolynomial::from_axis_polynomial(coefficients, axis)
            };
            let x = axis(&target_x, 2)?;
            let y = axis(&target_y, 2)?;
            let weight = axis(&target_weight, 2)?;
            let tangent_x = axis(&target_tangent_x, 2)?;
            let tangent_y = axis(&target_tangent_y, 2)?;

            // S=Q-P over the positive denominator W*(2*q*D).
            let source_x_rational = TrivariatePolynomial::sum_products(&[
                (&x, &contact_denominator, false),
                (&weight, &center_x.rational, true),
            ])?;
            let source_y_rational = TrivariatePolynomial::sum_products(&[
                (&y, &contact_denominator, false),
                (&weight, &center_y.rational, true),
            ])?;
            let source_x_radical = weight
                .multiply(&center_x.radical)?
                .scale(&Real::from(-1_i8))?;
            let source_y_radical = weight
                .multiply(&center_y.radical)?
                .scale(&Real::from(-1_i8))?;
            let source_common_denominator = weight.multiply(&contact_denominator)?;

            let source_rational_squared = TrivariatePolynomial::sum_products(&[
                (&source_x_rational, &source_x_rational, false),
                (&source_y_rational, &source_y_rational, false),
            ])?;
            let source_radical_squared = TrivariatePolynomial::sum_products(&[
                (&source_x_radical, &source_x_radical, false),
                (&source_y_radical, &source_y_radical, false),
            ])?;
            let incidence_rational = source_rational_squared
                .add(&source_radical_squared.multiply(&discriminant)?)?
                .subtract(
                    &source_common_denominator
                        .multiply(&source_common_denominator)?
                        .scale(&(&radial_distance * &radial_distance))?,
                )?;
            let incidence_radical = TrivariatePolynomial::sum_products(&[
                (&source_x_rational, &source_x_radical, false),
                (&source_y_rational, &source_y_radical, false),
            ])?
            .scale(&Real::from(2_i8))?;
            let incidence_projection = incidence_rational.multiply(&incidence_rational)?.subtract(
                &incidence_radical
                    .multiply(&incidence_radical)?
                    .multiply(&discriminant)?,
            )?;

            let radial_x_rational = &radial_x.rational;
            let radial_y_rational = &radial_y.rational;
            let radial_x_radical = &radial_x.radical;
            let radial_y_radical = &radial_y.radical;

            let cross_rational = TrivariatePolynomial::sum_products(&[
                (radial_x_rational, &source_y_rational, false),
                (radial_y_rational, &source_x_rational, true),
            ])?
            .add(
                &TrivariatePolynomial::sum_products(&[
                    (radial_x_radical, &source_y_radical, false),
                    (radial_y_radical, &source_x_radical, true),
                ])?
                .multiply(&discriminant)?,
            )?;
            let cross_radical = TrivariatePolynomial::sum_products(&[
                (radial_x_rational, &source_y_radical, false),
                (radial_y_rational, &source_x_radical, true),
                (radial_x_radical, &source_y_rational, false),
                (radial_y_radical, &source_x_rational, true),
            ])?;
            let dot_rational = TrivariatePolynomial::sum_products(&[
                (radial_x_rational, &source_x_rational, false),
                (radial_y_rational, &source_y_rational, false),
            ])?
            .add(
                &TrivariatePolynomial::sum_products(&[
                    (radial_x_radical, &source_x_radical, false),
                    (radial_y_radical, &source_y_radical, false),
                ])?
                .multiply(&discriminant)?,
            )?;
            let dot_radical = TrivariatePolynomial::sum_products(&[
                (radial_x_rational, &source_x_radical, false),
                (radial_y_rational, &source_y_radical, false),
                (radial_x_radical, &source_x_rational, false),
                (radial_y_radical, &source_y_rational, false),
            ])?;
            let radial_scale = &radial_distance * &normal_denominator;
            let half_scale = self.turn_sign() * &radial_scale;
            let selected_half_plane = SquareRootExpression {
                rational: cross_rational.scale(&half_scale)?,
                radical: cross_radical.scale(&half_scale)?,
            };
            let diameter = SquareRootExpression {
                rational: dot_rational.scale(&radial_scale)?,
                radical: dot_radical.scale(&radial_scale)?,
            };
            // Multiplying the physical diameter coordinate by
            // n^2*W*(2*q*D)^2 is positive and yields the expression above.
            let radius_squared_denominator = weight
                .multiply(&contact_denominator.multiply(&contact_denominator)?)?
                .scale(
                    &(&radial_distance
                        * &radial_distance
                        * &normal_denominator
                        * &normal_denominator),
                )?;

            // cross(T_circle,Q') = -turn*dot(S,Q'); all omitted projective
            // denominators are positive after weight normalization.
            let tangent_scale = -self.turn_sign();
            let tangent_cross = SquareRootExpression {
                rational: TrivariatePolynomial::sum_products(&[
                    (&source_x_rational, &tangent_x, false),
                    (&source_y_rational, &tangent_y, false),
                ])?
                .scale(&tangent_scale)?,
                radical: TrivariatePolynomial::sum_products(&[
                    (&source_x_radical, &tangent_x, false),
                    (&source_y_radical, &tangent_y, false),
                ])?
                .scale(&tangent_scale)?,
            };
            let angular_tangent = SquareRootExpression {
                rational: TrivariatePolynomial::sum_products(&[
                    (&source_x_rational, &tangent_y, false),
                    (&source_y_rational, &tangent_x, true),
                ])?,
                radical: TrivariatePolynomial::sum_products(&[
                    (&source_x_radical, &tangent_y, false),
                    (&source_y_radical, &tangent_x, true),
                ])?,
            };
            Ok((
                discriminant,
                incidence_rational,
                incidence_radical,
                incidence_projection,
                selected_half_plane,
                diameter,
                radius_squared_denominator,
                tangent_cross,
                angular_tangent,
            ))
        })();
        let (
            discriminant,
            incidence_rational,
            incidence_radical,
            incidence_projection,
            selected_half_plane,
            diameter,
            radius_squared_denominator,
            tangent_cross,
            angular_tangent,
        ) = decided!(Classification::from(system), Ok);
        let reduce = |polynomial| {
            trivariate_reduce_parameter_pair_relations(
                polynomial,
                &first_cusp_parameter,
                &second_cusp_parameter,
            )
        };

        Ok(Classification::Decided(
            BezierSelectedRadialCircleRationalSystem2 {
                pair_map,
                branch,
                discriminant: decided!(reduce(discriminant), Ok),
                incidence: SquareRootExpression {
                    rational: decided!(reduce(incidence_rational), Ok),
                    radical: decided!(reduce(incidence_radical), Ok),
                },
                incidence_projection: decided!(reduce(incidence_projection), Ok),
                selected_half_plane: decided!(
                    reduce_radical_coefficients(reduce, selected_half_plane),
                    Ok
                ),
                diameter: decided!(reduce_radical_coefficients(reduce, diameter), Ok),
                radius_squared_denominator: decided!(reduce(radius_squared_denominator), Ok),
                tangent_cross: decided!(reduce_radical_coefficients(reduce, tangent_cross), Ok),
                angular_tangent: decided!(reduce_radical_coefficients(reduce, angular_tangent), Ok),
            },
        ))
    }

    /// Builds the minimal-degree three-axis backend for a direct pair-radial circle
    /// against one analytic parallel. The target point is
    ///
    /// `Q = (X/W,Y/W) + d*J(H)/sqrt(S)`.
    ///
    /// If the selected circle center numerator is `C_r+C_k*k` over positive
    /// denominator `D`, set `V=(X*D-W*C)` and `M=W*D*d*J(H)`. Multiplication
    /// by the positive scale `W^2*D^2*sqrt(S)` turns circle incidence into
    ///
    /// `sqrt(S) * (|V|^2 + W^2*D^2*(d^2-r^2)) + 2*V dot M = 0`.
    ///
    /// Both vector terms remain affine in the authored pair radical `k`.
    /// Thus every predicate fits the shared two-square-root expression and
    /// avoids independently eliminating center and radial coordinates.
    /// Reduce both selected axes before taking each norm. A failed
    /// reduction blocks the candidate even if the raw equations fit.
    /// Preserve refusals when copying target weights, forming squared
    /// speed or sharing the completed system.
    pub(in crate::bezier_offset) fn direct_pair_radial_parallel_fast_path(
        &self,
        other: &BezierParallel2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<triomphe::Arc<BezierDirectPairRadialParallelFastPath2>>> {
        let frame = decided!(self.selected_radial_frame_system(policy)?, Ok);
        let source = other.source_power_basis()?;
        let differential = other.differential()?;
        let target_weight = decided!(
            crate::storage::copy(source.weight.unwrap_or(&[Real::one()])),
            Ok
        );
        let target_speed_squared =
            crate::bezier_power::squared_norm(&differential.tangent_x, &differential.tangent_y)?;
        let radial_distance = self.radial_distance().clone();
        let turn = self.turn_sign();
        let BezierSelectedRadialCircleFrameSystem2 {
            pair_map,
            canonical_pair_field: _,
            branch,
            discriminant: pair_discriminant,
            denominator: contact_denominator,
            center_x,
            center_y,
            radial_x,
            radial_y,
            normal_denominator,
        } = frame;
        let Some([first_parameter, second_parameter]) = pair_map.compact_source_parameters() else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        let system = (|| {
            let axis = |coefficients: &[Real]| {
                TrivariatePolynomial::from_axis_polynomial_or_zero(coefficients, 2)
            };
            let zero = || TrivariatePolynomial::from_axis_polynomial(&[Real::zero()], 2);
            let x = axis(source.x_numerator)?;
            let y = axis(source.y_numerator)?;
            let weight = axis(&target_weight)?;
            let tangent_x = axis(&differential.tangent_x)?;
            let tangent_y = axis(&differential.tangent_y)?;
            let candidate_speed_squared = axis(&target_speed_squared)?;
            let common_denominator = weight.multiply(&contact_denominator)?;
            let common_denominator_squared = common_denominator.multiply(&common_denominator)?;

            // V=W*D*(P-C), retained as one value in the pair field.
            let source_x = SquareRootExpression::from_rational(x.multiply(&contact_denominator)?)?
                .subtract(&center_x.multiply_rational(&weight)?)?;
            let source_y = SquareRootExpression::from_rational(y.multiply(&contact_denominator)?)?
                .subtract(&center_y.multiply_rational(&weight)?)?;

            // M=W*D*d*J(H). It is rational in the retained pair field and
            // perpendicular to H by construction.
            let normal_x = tangent_y.scale(&(-other.distance()))?;
            let normal_y = tangent_x.scale(other.distance())?;
            let normal_common_x = common_denominator.multiply(&normal_x)?;
            let normal_common_y = common_denominator.multiply(&normal_y)?;

            let source_squared = source_x
                .square(&pair_discriminant)?
                .add(&source_y.square(&pair_discriminant)?)?;
            let distance_radius =
                other.distance() * other.distance() - &radial_distance * &radial_distance;
            let circle_speed_group = source_squared.add(&SquareRootExpression::from_rational(
                common_denominator_squared.scale(&distance_radius)?,
            )?)?;
            let circle_retained_group = source_x
                .multiply_rational(&normal_common_x)?
                .add(&source_y.multiply_rational(&normal_common_y)?)?
                .scale(&Real::from(2_i8))?;
            let incidence = TwoSquareRootExpression {
                product: circle_speed_group.radical,
                first: circle_retained_group.radical,
                second: circle_speed_group.rational,
                rational: circle_retained_group.rational,
            };

            let pair_cross =
                |first_x: &SquareRootExpression<TrivariatePolynomial>,
                 first_y: &SquareRootExpression<TrivariatePolynomial>,
                 second_x: &SquareRootExpression<TrivariatePolynomial>,
                 second_y: &SquareRootExpression<TrivariatePolynomial>| {
                    first_x
                        .multiply(second_y, &pair_discriminant)?
                        .subtract(&first_y.multiply(second_x, &pair_discriminant)?)
                };
            let pair_dot =
                |first_x: &SquareRootExpression<TrivariatePolynomial>,
                 first_y: &SquareRootExpression<TrivariatePolynomial>,
                 second_x: &SquareRootExpression<TrivariatePolynomial>,
                 second_y: &SquareRootExpression<TrivariatePolynomial>| {
                    first_x
                        .multiply(second_x, &pair_discriminant)?
                        .add(&first_y.multiply(second_y, &pair_discriminant)?)
                };
            let rational_pair =
                |polynomial: TrivariatePolynomial| SquareRootExpression::from_rational(polynomial);
            let normal_common_x_pair = rational_pair(normal_common_x.clone())?;
            let normal_common_y_pair = rational_pair(normal_common_y.clone())?;
            let source_cross = pair_cross(&radial_x, &radial_y, &source_x, &source_y)?;
            let normal_cross = pair_cross(
                &radial_x,
                &radial_y,
                &normal_common_x_pair,
                &normal_common_y_pair,
            )?;
            let source_dot = pair_dot(&radial_x, &radial_y, &source_x, &source_y)?;
            let normal_dot = pair_dot(
                &radial_x,
                &radial_y,
                &normal_common_x_pair,
                &normal_common_y_pair,
            )?;
            let radial_scale = &radial_distance * &normal_denominator;
            let angular_expression =
                |speed_group: SquareRootExpression<TrivariatePolynomial>,
                 retained_group: SquareRootExpression<TrivariatePolynomial>,
                 scale: &Real| {
                    Ok::<_, UncertaintyReason>(TwoSquareRootExpression {
                        product: speed_group.radical.multiply(&weight)?.scale(scale)?,
                        first: retained_group.radical.multiply(&weight)?.scale(scale)?,
                        second: speed_group.rational.multiply(&weight)?.scale(scale)?,
                        rational: retained_group.rational.multiply(&weight)?.scale(scale)?,
                    })
                };
            let selected_half_plane =
                angular_expression(source_cross, normal_cross, &(&turn * &radial_scale))?;
            let diameter = angular_expression(source_dot, normal_dot, &radial_scale)?;
            let radius_squared_denominator = TwoSquareRootExpression {
                product: zero()?,
                first: zero()?,
                second: common_denominator_squared.scale(
                    &(&radial_distance
                        * &radial_distance
                        * &normal_denominator
                        * &normal_denominator),
                )?,
                rational: zero()?,
            };

            // The parallel derivative is a scalar multiple of H on every
            // regular cell. These retain the circle/source-tangent cross and
            // dot signs under one common positive W^2*D scale.
            let tangent_x_pair = rational_pair(tangent_x.clone())?;
            let tangent_y_pair = rational_pair(tangent_y.clone())?;
            let source_dot_tangent =
                pair_dot(&source_x, &source_y, &tangent_x_pair, &tangent_y_pair)?;
            let tangent_cross_source = source_dot_tangent
                .multiply_rational(&weight)?
                .scale(&(-&turn))?;
            let source_cross_tangent =
                pair_cross(&source_x, &source_y, &tangent_x_pair, &tangent_y_pair)?;
            let normal_cross_tangent = TrivariatePolynomial::sum_products(&[
                (&normal_common_x, &tangent_y, false),
                (&normal_common_y, &tangent_x, true),
            ])?;
            let tangent_dot_source = TwoSquareRootExpression {
                product: source_cross_tangent
                    .radical
                    .multiply(&weight)?
                    .scale(&turn)?,
                first: zero()?,
                second: source_cross_tangent
                    .rational
                    .multiply(&weight)?
                    .scale(&turn)?,
                rational: normal_cross_tangent.multiply(&weight)?.scale(&turn)?,
            };

            Ok((
                pair_discriminant,
                candidate_speed_squared,
                incidence,
                selected_half_plane,
                diameter,
                radius_squared_denominator,
                tangent_cross_source,
                tangent_dot_source,
            ))
        })();
        let (
            pair_discriminant,
            candidate_speed_squared,
            incidence,
            selected_half_plane,
            diameter,
            radius_squared_denominator,
            tangent_cross_source,
            tangent_dot_source,
        ) = decided!(Classification::from(system), Ok);
        let reduce = |polynomial| {
            trivariate_reduce_parameter_pair_relations(
                polynomial,
                &first_parameter,
                &second_parameter,
            )
        };

        let reduce_two = |expression: TwoSquareRootExpression<TrivariatePolynomial>| {
            Classification::Decided(TwoSquareRootExpression {
                product: decided!(reduce(expression.product)),
                first: decided!(reduce(expression.first)),
                second: decided!(reduce(expression.second)),
                rational: decided!(reduce(expression.rational)),
            })
        };
        let pair_discriminant = decided!(reduce(pair_discriminant), Ok);
        let candidate_speed_squared = decided!(reduce(candidate_speed_squared), Ok);
        let incidence = decided!(reduce_two(incidence), Ok);
        let norm = decided!(
            Classification::from(
                incidence.second_norm(&pair_discriminant, &candidate_speed_squared)
            ),
            Ok
        );
        let incidence_candidate_norm = decided!(reduce_radical_coefficients(reduce, norm), Ok);
        let projection = decided!(
            Classification::from(incidence_candidate_norm.projection(&pair_discriminant)),
            Ok
        );
        let incidence_projection = decided!(reduce(projection), Ok);
        Ok(Classification::from(crate::storage::proof_owner(
            BezierDirectPairRadialParallelFastPath2 {
                pair_map,
                branch,
                pair_discriminant,
                candidate_speed_squared,
                incidence,
                incidence_candidate_norm,
                incidence_projection,
                selected_half_plane: decided!(reduce_two(selected_half_plane), Ok),
                diameter: decided!(reduce_two(diameter), Ok),
                radius_squared_denominator: decided!(reduce_two(radius_squared_denominator), Ok),
                tangent_cross_source: decided!(
                    reduce_radical_coefficients(reduce, tangent_cross_source),
                    Ok
                ),
                tangent_dot_source: decided!(reduce_two(tangent_dot_source), Ok),
                target_weight,
                target_speed_squared,
            },
        )))
    }

    /// Builds the exact equations needed to intersect this selected half circle
    /// with one finite rational Bezier. The first variable is the retained cusp
    /// parameter; the second is the rational curve parameter.
    pub(in crate::bezier_offset) fn selected_parallel_normal_rational_system(
        &self,
        other: &RationalBezier2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSelectedParallelNormalCircleRationalSystem2>> {
        let frame = self.data.frame.parallel_normal().ok_or_else(|| {
            CurveError::Topology(
                "a rational selected-circle frame entered the parallel-normal system".into(),
            )
        })?;
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a parallel-normal selected circle crossed predicate policies".into(),
            ));
        }
        // Circle construction certified the finite source and its nonzero
        // tangent at this selected parameter. Other source parameters are not
        // part of the circle: a remote cusp or pole cannot invalidate it.
        let source = frame.center_support.source_power_basis()?;
        let differential = frame.center_support.differential()?;
        match other.denominator_sign(range) {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "a finite rational circle candidate had a zero denominator".into(),
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }

        let other = other.homogeneous_power_basis()?;
        let unit = [Real::one()];
        let source_weight = source.weight.unwrap_or(&unit);
        let delta_x = bivariate_parameter_difference(
            source_weight,
            &other.x_numerator,
            source.x_numerator,
            &other.weight,
        )?;
        let delta_y = bivariate_parameter_difference(
            source_weight,
            &other.y_numerator,
            source.y_numerator,
            &other.weight,
        )?;
        let weight = bivariate_outer_product(source_weight, &other.weight)?;
        let weight_squared = bivariate_multiply(&weight, &weight);
        let speed_squared = bivariate_outer_product(
            &polynomial_add(
                &polynomial_multiply(&differential.tangent_x, &differential.tangent_x),
                &polynomial_multiply(&differential.tangent_y, &differential.tangent_y),
            ),
            &unit,
        )?;
        let normal_projection =
            bivariate_multiply_first_parameter(&delta_y, &differential.tangent_x)?.difference(
                &bivariate_multiply_first_parameter(&delta_x, &differential.tangent_y)?,
            )?;
        let tangent_projection =
            bivariate_multiply_first_parameter(&delta_x, &differential.tangent_x)?.sum(
                &bivariate_multiply_first_parameter(&delta_y, &differential.tangent_y)?,
            )?;
        let center_distance = frame.center_support.distance();
        let radius = self.radial_distance();
        let rational = bivariate_add(
            &bivariate_add(
                &bivariate_multiply(&delta_x, &delta_x),
                &bivariate_multiply(&delta_y, &delta_y),
            ),
            &bivariate_scale(
                weight_squared.clone(),
                &(center_distance * center_distance - radius * radius),
            ),
        );
        let radical = bivariate_scale(
            bivariate_multiply(&weight, &normal_projection),
            &(Real::from(-2_i8) * center_distance),
        );
        let incidence = bivariate_subtract(
            &bivariate_multiply(&bivariate_multiply(&rational, &rational), &speed_squared),
            &bivariate_multiply(&radical, &radical),
        );
        let selected_half_plane = bivariate_scale(
            bivariate_multiply(&weight, &tangent_projection),
            &(-self.turn_sign() * radius),
        );
        let diameter = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(weight_squared.clone(), &(-radius * center_distance)),
            radical: bivariate_scale(bivariate_multiply(&weight, &normal_projection), radius),
        };
        let radius_squared_denominator =
            bivariate_scale(weight_squared.clone(), &(radius * radius));

        let other_x_derivative =
            polynomial_quotient_derivative_numerator(&other.x_numerator, &other.weight)?;
        let other_y_derivative =
            polynomial_quotient_derivative_numerator(&other.y_numerator, &other.weight)?;
        let other_x_derivative = bivariate_outer_product(&unit, &other_x_derivative)?;
        let other_y_derivative = bivariate_outer_product(&unit, &other_y_derivative)?;
        let radial_dot_tangent = bivariate_add(
            &bivariate_multiply(&delta_x, &other_x_derivative),
            &bivariate_multiply(&delta_y, &other_y_derivative),
        );
        let center_cross_tangent =
            bivariate_multiply_first_parameter(&other_y_derivative, &differential.tangent_x)?
                .difference(&bivariate_multiply_first_parameter(
                    &other_x_derivative,
                    &differential.tangent_y,
                )?)?;
        let radial_cross_tangent = bivariate_subtract(
            &bivariate_multiply(&delta_x, &other_y_derivative),
            &bivariate_multiply(&delta_y, &other_x_derivative),
        );
        let source_tangent_dot_tangent =
            bivariate_multiply_first_parameter(&other_x_derivative, &differential.tangent_x)?.sum(
                &bivariate_multiply_first_parameter(&other_y_derivative, &differential.tangent_y)?,
            )?;
        let tangent_scale = -self.turn_sign();
        let tangent_cross = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(
                bivariate_multiply(&weight, &radial_dot_tangent),
                &tangent_scale,
            ),
            radical: bivariate_scale(
                bivariate_multiply(&weight_squared, &center_cross_tangent),
                &(&tangent_scale * -center_distance.clone()),
            ),
        };
        let angular_tangent = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_multiply(&weight, &radial_cross_tangent),
            radical: bivariate_scale(
                bivariate_multiply(&weight_squared, &source_tangent_dot_tangent),
                center_distance,
            ),
        };
        Ok(Classification::Decided(
            BezierSelectedParallelNormalCircleRationalSystem2 {
                incidence,
                circle: BezierAlgebraicCuspTwoTermExpression2 { rational, radical },
                selected_half_plane,
                diameter,
                radius_squared_denominator,
                speed_squared,
                tangent_cross,
                angular_tangent,
            },
        ))
    }

    /// Builds the retained two-normal system for a general selected circle
    /// against an independently parameterized analytic parallel.
    ///
    /// The fixed-distance projection is shared with analytic chamfers. The
    /// additional expressions select this finite semicircle, distinguish its
    /// diameter endpoints, and orient target tangency without flattening
    /// either positive source-speed radical.
    pub(in crate::bezier_offset) fn selected_parallel_normal_parallel_system(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierSelectedParallelNormalCircleParallelSystem2>> {
        let frame = self.data.frame.parallel_normal().ok_or_else(|| {
            CurveError::Topology(
                "a rational selected-circle frame entered the two-normal system".into(),
            )
        })?;
        if !policy.accepts_retained_policy(frame.policy) {
            return Err(CurveError::Topology(
                "a parallel-normal selected circle crossed predicate policies".into(),
            ));
        }
        let radius_squared = self.radial_distance() * self.radial_distance();
        let BezierParallelFixedDistanceSystem2 {
            incidence,
            center_speed_squared,
            candidate_speed_squared,
            squared_branch,
            circle,
        } = decided!(
            parallel_fixed_distance_system(
                &frame.center_support,
                other,
                &radius_squared,
                range,
                &frame.center_parameter,
                policy,
            )?,
            Ok
        );

        let center_source = frame.center_support.source_power_basis()?;
        let candidate_source = other.source_power_basis()?;
        let center_differential = frame.center_support.differential()?;
        let candidate_differential = other.differential()?;
        let unit = [Real::one()];
        let center_weight = center_source.weight.unwrap_or(&unit);
        let candidate_weight = candidate_source.weight.unwrap_or(&unit);
        let weight = bivariate_outer_product(center_weight, candidate_weight)?;
        let weight_squared = bivariate_multiply(&weight, &weight);
        let delta_x = bivariate_parameter_difference(
            center_weight,
            candidate_source.x_numerator,
            center_source.x_numerator,
            candidate_weight,
        )?;
        let delta_y = bivariate_parameter_difference(
            center_weight,
            candidate_source.y_numerator,
            center_source.y_numerator,
            candidate_weight,
        )?;
        let center_tangent_projection =
            bivariate_multiply_first_parameter(&delta_x, &center_differential.tangent_x)?.sum(
                &bivariate_multiply_first_parameter(&delta_y, &center_differential.tangent_y)?,
            )?;
        let candidate_tangent_x =
            bivariate_outer_product(&unit, &candidate_differential.tangent_x)?;
        let candidate_tangent_y =
            bivariate_outer_product(&unit, &candidate_differential.tangent_y)?;
        let candidate_tangent_projection = bivariate_add(
            &bivariate_multiply(&delta_x, &candidate_tangent_x),
            &bivariate_multiply(&delta_y, &candidate_tangent_y),
        );
        let candidate_tangent_cross = bivariate_subtract(
            &bivariate_multiply(&delta_x, &candidate_tangent_y),
            &bivariate_multiply(&delta_y, &candidate_tangent_x),
        );
        let center_normal_projection =
            bivariate_multiply_first_parameter(&delta_y, &center_differential.tangent_x)?
                .difference(&bivariate_multiply_first_parameter(
                    &delta_x,
                    &center_differential.tangent_y,
                )?)?;
        let tangent_cross = bivariate_subtract(
            &bivariate_outer_product(
                &center_differential.tangent_x,
                &candidate_differential.tangent_y,
            )?,
            &bivariate_outer_product(
                &center_differential.tangent_y,
                &candidate_differential.tangent_x,
            )?,
        );
        let tangent_dot = bivariate_add(
            &bivariate_outer_product(
                &center_differential.tangent_x,
                &candidate_differential.tangent_x,
            )?,
            &bivariate_outer_product(
                &center_differential.tangent_y,
                &candidate_differential.tangent_y,
            )?,
        );
        let half_scale = -self.turn_sign() * self.radial_distance();
        let selected_half_plane = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(
                bivariate_multiply(&weight, &center_tangent_projection),
                &half_scale,
            ),
            radical: bivariate_scale(
                bivariate_multiply(&weight_squared, &tangent_cross),
                &(-half_scale.clone() * other.distance()),
            ),
        };
        let diameter = BezierParallelTwoNormalExpression2 {
            product: bivariate_scale(
                weight_squared.clone(),
                &(-self.radial_distance() * frame.center_support.distance()),
            ),
            center: BivariatePolynomial::new(vec![vec![Real::zero()]]),
            candidate: bivariate_scale(
                bivariate_multiply(&weight, &center_normal_projection),
                self.radial_distance(),
            ),
            rational: bivariate_scale(
                bivariate_multiply(&weight_squared, &tangent_dot),
                &(self.radial_distance() * other.distance()),
            ),
        };
        let radius_squared_denominator = bivariate_scale(weight_squared.clone(), &radius_squared);
        let tangent_cross_source = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(
                bivariate_multiply(&weight, &candidate_tangent_projection),
                &(-self.turn_sign()),
            ),
            radical: bivariate_scale(
                bivariate_multiply(&weight_squared, &tangent_cross),
                &(self.turn_sign() * frame.center_support.distance()),
            ),
        };
        // If A and B are the two homogeneous source tangents, x=|A|,
        // y=|B|, W is the common position denominator, and D is the
        // center-to-candidate position numerator, the selected-circle
        // tangent dot B has the sign of
        //
        //   turn * (W*x*(D cross B) - d_b*W^2*x*y
        //           + d_a*W^2*(A dot B)).
        //
        // This has the same positive W^2*x scale as
        // `tangent_cross_source` after that one-normal expression is lifted
        // into the two-normal basis. Retaining both expressions lets later
        // round and miter predicates sign arbitrary linear combinations
        // without constructing either unit tangent.
        let tangent_dot_source = BezierParallelTwoNormalExpression2 {
            product: bivariate_scale(
                weight_squared.clone(),
                &(-self.turn_sign() * other.distance()),
            ),
            center: bivariate_scale(
                bivariate_multiply(&weight, &candidate_tangent_cross),
                &self.turn_sign(),
            ),
            candidate: BivariatePolynomial::new(vec![vec![Real::zero()]]),
            rational: bivariate_scale(
                bivariate_multiply(&weight_squared, &tangent_dot),
                &(self.turn_sign() * frame.center_support.distance()),
            ),
        };
        Ok(Classification::Decided(
            BezierSelectedParallelNormalCircleParallelSystem2 {
                incidence,
                squared_branch,
                circle,
                selected_half_plane,
                diameter,
                radius_squared_denominator,
                tangent_cross_source,
                tangent_dot_source,
                center_speed_squared,
                candidate_speed_squared,
            },
        ))
    }

    /// Build the circle incidence, semicircle and diameter tests and
    /// oriented tangent numerators in homogeneous coordinates. Requires
    /// a rational frame and the target’s homogeneous power basis. The
    /// consumer still has to isolate and select the actual contacts.
    /// A refused separable product blocks the system before root isolation.
    pub(crate) fn rational_system(
        &self,
        other: &RationalBezier2,
    ) -> CurveResult<BezierAlgebraicCuspCircleRationalSystem2> {
        let frame = &self.data.frame.rational_required()?.data;
        let other = other.homogeneous_power_basis()?;
        let (center_x, center_y) = self
            .data
            .frame
            .point_numerators_at_parallel_distance(&self.center_parallel_distance())?;
        let dx = bivariate_parameter_difference(
            &frame.denominator,
            &other.x_numerator,
            &center_x,
            &other.weight,
        )?;
        let dy = bivariate_parameter_difference(
            &frame.denominator,
            &other.y_numerator,
            &center_y,
            &other.weight,
        )?;
        let common_denominator = bivariate_outer_product(&frame.denominator, &other.weight)?;
        let radius_squared_denominator = bivariate_scale(
            bivariate_multiply(&common_denominator, &common_denominator),
            &(&self.data.radial_distance * &self.data.radial_distance),
        );
        let incidence = bivariate_subtract(
            &bivariate_add(&bivariate_multiply(&dx, &dx), &bivariate_multiply(&dy, &dy)),
            &radius_squared_denominator,
        );

        // Multiplication by W changes `cross(R, Q-C)` into a quantity with
        // denominator W^2 D_c^2, so its sign is independent of projective
        // weight and frame-denominator orientation.
        let radial_cross =
            bivariate_multiply_first_parameter(&dy, &frame.normal_x_numerator)?.difference(
                &bivariate_multiply_first_parameter(&dx, &frame.normal_y_numerator)?,
            )?;
        let other_weight = bivariate_outer_product(&[Real::one()], &other.weight)?;
        let selected_half_plane = bivariate_scale(
            bivariate_multiply(&radial_cross, &other_weight),
            &(&self.turn_sign() * &self.data.radial_distance),
        );
        let radial_dot = bivariate_multiply_first_parameter(&dx, &frame.normal_x_numerator)?.sum(
            &bivariate_multiply_first_parameter(&dy, &frame.normal_y_numerator)?,
        )?;
        let diameter_side = bivariate_scale(
            bivariate_multiply(&radial_dot, &other_weight),
            &self.data.radial_distance,
        );

        let other_x_derivative =
            polynomial_quotient_derivative_numerator(&other.x_numerator, &other.weight)?;
        let other_y_derivative =
            polynomial_quotient_derivative_numerator(&other.y_numerator, &other.weight)?;
        let other_x_derivative_bivariate =
            bivariate_outer_product(&[Real::one()], &other_x_derivative)?;
        let other_y_derivative_bivariate =
            bivariate_outer_product(&[Real::one()], &other_y_derivative)?;
        let radial_dot_tangent = bivariate_add(
            &bivariate_multiply(&dx, &other_x_derivative_bivariate),
            &bivariate_multiply(&dy, &other_y_derivative_bivariate),
        );
        let tangent_cross = bivariate_scale(
            bivariate_multiply(&radial_dot_tangent, &common_denominator),
            &(-self.turn_sign()),
        );
        let angular_tangent = bivariate_multiply(
            &bivariate_subtract(
                &bivariate_multiply(&dx, &other_y_derivative_bivariate),
                &bivariate_multiply(&dy, &other_x_derivative_bivariate),
            ),
            &common_denominator,
        );
        Ok(BezierAlgebraicCuspCircleRationalSystem2 {
            incidence,
            selected_half_plane,
            diameter_side,
            radius_squared_denominator,
            tangent_cross,
            angular_tangent,
        })
    }

    /// Formal homogeneous equations. Intersection admission owns the finite
    /// source/normal proof; retained maps only replay its certified contacts.
    /// A refused product grid cannot establish a contact or its orientation.
    pub(in crate::bezier_offset) fn parallel_system(
        &self,
        other: &BezierParallel2,
    ) -> CurveResult<BezierAlgebraicCuspSemicircleParallelSystem2> {
        let source = other.source_power_basis()?;
        let differential = other.differential()?;

        let unit_weight = [Real::one()];
        let weight = source.weight.unwrap_or(&unit_weight);
        let frame = &self.data.frame.rational_required()?.data;
        let (center_x, center_y) = self
            .data
            .frame
            .point_numerators_at_parallel_distance(&self.center_parallel_distance())?;
        let delta_x = bivariate_parameter_difference(
            &frame.denominator,
            source.x_numerator,
            &center_x,
            weight,
        )?;
        let delta_y = bivariate_parameter_difference(
            &frame.denominator,
            source.y_numerator,
            &center_y,
            weight,
        )?;
        let common_denominator = bivariate_outer_product(&frame.denominator, weight)?;
        let common_denominator_squared =
            bivariate_multiply(&common_denominator, &common_denominator);
        let speed_squared = polynomial_add(
            &polynomial_multiply(&differential.tangent_x, &differential.tangent_x),
            &polynomial_multiply(&differential.tangent_y, &differential.tangent_y),
        );
        let speed_squared = bivariate_outer_product(&unit_weight, &speed_squared)?;
        let tangent_x = bivariate_outer_product(&unit_weight, &differential.tangent_x)?;
        let tangent_y = bivariate_outer_product(&unit_weight, &differential.tangent_y)?;
        let squared_delta = bivariate_add(
            &bivariate_multiply(&delta_x, &delta_x),
            &bivariate_multiply(&delta_y, &delta_y),
        );
        let distance_square_delta = other.distance() * other.distance()
            - &self.data.radial_distance * &self.data.radial_distance;
        let circle_rational = bivariate_add(
            &squared_delta,
            &bivariate_scale(common_denominator_squared.clone(), &distance_square_delta),
        );
        let delta_dot_normal_numerator = bivariate_subtract(
            &bivariate_multiply(&delta_x, &tangent_y),
            &bivariate_multiply(&delta_y, &tangent_x),
        );
        let circle_radical = bivariate_scale(
            bivariate_multiply(&delta_dot_normal_numerator, &common_denominator),
            &(-Real::from(2_i8) * other.distance()),
        );
        let incidence = bivariate_subtract(
            &bivariate_multiply(
                &bivariate_multiply(&circle_rational, &circle_rational),
                &speed_squared,
            ),
            &bivariate_multiply(&circle_radical, &circle_radical),
        );

        let weight_polynomial = bivariate_outer_product(&unit_weight, weight)?;
        let weight_squared = polynomial_multiply(weight, weight);
        let frame_denominator_weight_squared =
            bivariate_outer_product(&frame.denominator, &weight_squared)?;
        let frame_normal_cross_delta =
            bivariate_multiply_first_parameter(&delta_y, &frame.normal_x_numerator)?.difference(
                &bivariate_multiply_first_parameter(&delta_x, &frame.normal_y_numerator)?,
            )?;
        let frame_normal_dot_tangent = bivariate_add(
            &bivariate_outer_product(&frame.normal_x_numerator, &differential.tangent_x)?,
            &bivariate_outer_product(&frame.normal_y_numerator, &differential.tangent_y)?,
        );
        let half_scale = &self.turn_sign() * &self.data.radial_distance;
        let selected_half_plane = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(
                bivariate_multiply(&frame_normal_cross_delta, &weight_polynomial),
                &half_scale,
            ),
            radical: bivariate_scale(
                bivariate_multiply(&frame_normal_dot_tangent, &frame_denominator_weight_squared),
                &(other.distance() * &half_scale),
            ),
        };

        let frame_normal_dot_delta =
            bivariate_multiply_first_parameter(&delta_x, &frame.normal_x_numerator)?.sum(
                &bivariate_multiply_first_parameter(&delta_y, &frame.normal_y_numerator)?,
            )?;
        let frame_normal_cross_tangent = bivariate_subtract(
            &bivariate_outer_product(&frame.normal_x_numerator, &differential.tangent_y)?,
            &bivariate_outer_product(&frame.normal_y_numerator, &differential.tangent_x)?,
        );
        let diameter_side = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(
                bivariate_multiply(&frame_normal_dot_delta, &weight_polynomial),
                &self.data.radial_distance,
            ),
            radical: bivariate_scale(
                bivariate_multiply(
                    &frame_normal_cross_tangent,
                    &frame_denominator_weight_squared,
                ),
                &(-other.distance() * &self.data.radial_distance),
            ),
        };
        let radius_squared_denominator = bivariate_scale(
            common_denominator_squared.clone(),
            &(&self.data.radial_distance * &self.data.radial_distance),
        );
        let delta_dot_tangent = bivariate_add(
            &bivariate_multiply(&delta_x, &tangent_x),
            &bivariate_multiply(&delta_y, &tangent_y),
        );
        let tangent_cross_source = bivariate_scale(
            bivariate_multiply(&delta_dot_tangent, &common_denominator),
            &(-self.turn_sign()),
        );
        // The selected-circle tangent is `turn * J(radius)`.  Its dot with
        // the target source tangent therefore has the sign of
        //
        //   turn * (delta cross tangent - distance * |tangent|).
        //
        // Multiplying by the square of the common point denominator keeps its
        // sign independent of both projective gauges and leaves one positive
        // speed radical for exact branch replay.
        let delta_cross_tangent = bivariate_subtract(
            &bivariate_multiply(&delta_x, &tangent_y),
            &bivariate_multiply(&delta_y, &tangent_x),
        );
        let tangent_dot_source = BezierAlgebraicCuspTwoTermExpression2 {
            rational: bivariate_scale(
                bivariate_multiply(&delta_cross_tangent, &common_denominator),
                &self.turn_sign(),
            ),
            radical: bivariate_scale(
                bivariate_multiply(&common_denominator_squared, &speed_squared),
                &(-self.turn_sign() * other.distance()),
            ),
        };
        Ok(BezierAlgebraicCuspSemicircleParallelSystem2 {
            incidence,
            circle: BezierAlgebraicCuspTwoTermExpression2 {
                rational: circle_rational,
                radical: circle_radical,
            },
            selected_half_plane,
            diameter_side,
            radius_squared_denominator,
            speed_squared,
            tangent_cross_source,
            tangent_dot_source,
        })
    }

    /// Signs one linear combination of this circle tangent crossed and dotted
    /// with the analytic parallel's source tangent at a published contact.
    pub(in crate::bezier_offset) fn parallel_contact_tangent_cross_dot_source_sign(
        &self,
        other: &BezierParallel2,
        contact: &BezierAlgebraicCuspSemicircleParallelContact2,
        cross_scale: &Real,
        dot_scale: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(self.consume_frame_policy(policy)?, Ok);
        if let Some((_, distance)) = decided!(
            self.retained_parallel_normal_contact(other, &contact.parallel_parameter, policy)?,
            Ok
        ) && let Some(sign) = decided!(
            optional_predicate(crate::classify::classified_real_sign(
                &(-self.turn_sign() * distance * dot_scale),
                policy
            )),
            Ok
        ) {
            // turn*J(distance*N) is -turn*distance times the unit source
            // tangent. Its cross is zero and its dot has this scalar sign.
            return Ok(Classification::Decided(sign));
        }
        if self.uses_selected_radial_frame() || self.uses_selected_chord_normal_frame() {
            let map = decided!(self.parallel_parameter_map(other, policy)?, Ok);
            return map.tangent_cross_dot_source_sign(contact, cross_scale, dot_scale, policy);
        }
        let system = self.parallel_system(other)?;
        let incidence = decided!(
            reduce_algebraic_cusp_bivariate(system.incidence, self.cusp_parameter(), policy)?,
            Ok
        );
        let mut tangent_dot = decided!(
            reduce_algebraic_cusp_radical_expression(
                system.tangent_dot_source,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        let tangent_cross = decided!(
            reduce_algebraic_cusp_bivariate(
                system.tangent_cross_source,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        tangent_dot.rational = bivariate_add(
            &bivariate_scale(tangent_cross, cross_scale),
            &bivariate_scale(tangent_dot.rational, dot_scale),
        );
        tangent_dot.radical = bivariate_scale(tangent_dot.radical, dot_scale);
        let speed_squared = decided!(
            reduce_algebraic_cusp_bivariate(system.speed_squared, self.cusp_parameter(), policy,)?,
            Ok
        );
        let cusp_parameter = BezierParameter2::Algebraic(self.cusp_parameter().clone());
        let sign = if matches!(
            contact.correlation,
            BezierAlgebraicCuspSemicircleParallelCorrelation2::Map
        ) {
            algebraic_cusp_correlated_radical_sum_sign(
                &incidence,
                &tangent_dot,
                &speed_squared,
                &cusp_parameter,
                &contact.parallel_parameter,
                policy,
            )?
        } else {
            algebraic_cusp_independent_radical_sum_sign(
                &tangent_dot,
                &speed_squared,
                &cusp_parameter,
                &contact.parallel_parameter,
                policy,
            )?
        };
        Ok(sign)
    }

    /// Returns the exact selected-circle tangent dot analytic-parallel tangent
    /// sign for one contact published by [`Self::parallel_intersections`].
    pub(crate) fn parallel_contact_tangent_dot_sign(
        &self,
        other: &BezierParallel2,
        contact: &BezierAlgebraicCuspSemicircleParallelContact2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<RealSign>> {
        let sign = self.parallel_contact_tangent_cross_dot_source_sign(
            other,
            contact,
            &Real::zero(),
            &Real::one(),
            policy,
        )?;
        Ok(
            match decided!(
                other.apply_parallel_derivative_scale_to_tangent_sign(
                    sign,
                    &contact.parallel_parameter,
                    None,
                    policy,
                )?,
                Ok
            ) {
                Some(sign) => Classification::Decided(sign),
                None => Classification::Uncertain(UncertaintyReason::Predicate),
            },
        )
    }

    /// Replays the exact tangent topology at a selected-normal diameter
    /// endpoint retained in the same source chart.
    ///
    /// At the start/end of the rational half-circle, both the circle tangent
    /// orientation and the side containing its center are signed products of
    /// the retained radius, circle turn, and parallel derivative scale. No
    /// Cartesian center or endpoint field is required.
    pub(crate) fn parallel_contact_endpoint_tangent_topology(
        &self,
        other: &BezierParallel2,
        contact: &BezierAlgebraicCuspSemicircleParallelContact2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(RealSign, crate::classify::LineSide)>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let Some(frame) = self.data.frame.parallel_normal() else {
            return Ok(Classification::Decided(None));
        };
        decided!(self.consume_frame_policy(policy)?, Ok);
        let shares_tangent_parameter = other.source() == frame.center_support.source()
            && decided!(
                optional_predicate(
                    frame
                        .center_parameter
                        .same_value(&contact.parallel_parameter.clone().into(), policy)?
                ),
                Ok
            ) == Some(true);
        if !shares_tangent_parameter {
            return Ok(Classification::Decided(None));
        }
        let endpoint_factor = match contact.location {
            BezierAlgebraicCuspSemicircleContactLocation2::Start => RealSign::Negative,
            BezierAlgebraicCuspSemicircleContactLocation2::End => RealSign::Positive,
            BezierAlgebraicCuspSemicircleContactLocation2::Interior => {
                return Ok(Classification::Decided(None));
            }
        };
        let radial_sign = match real_sign(self.radial_distance(), policy) {
            Some(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
            Some(RealSign::Zero) => {
                return Err(CurveError::Topology(
                    "a selected-normal endpoint tangent retained a zero radius".into(),
                ));
            }
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        };
        let derivative_scale = match other
            .parallel_derivative_scale_sign(&contact.parallel_parameter.clone().into(), policy)?
        {
            Classification::Decided(sign @ (RealSign::Negative | RealSign::Positive)) => sign,
            Classification::Decided(RealSign::Zero) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let center_side_sign =
            product_sign(endpoint_factor, product_sign(radial_sign, derivative_scale));
        let center_side = match center_side_sign {
            RealSign::Positive => crate::classify::LineSide::Left,
            RealSign::Negative => crate::classify::LineSide::Right,
            RealSign::Zero => unreachable!("nonzero endpoint factors have a nonzero product"),
        };
        let turn_sign = if self.is_clockwise() {
            RealSign::Negative
        } else {
            RealSign::Positive
        };
        let tangent_dot_sign = product_sign(center_side_sign, turn_sign);
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "selected-circle-parallel-tangent-topology",
            "retained-affine-endpoint",
        );
        Ok(Classification::Decided(Some((
            tangent_dot_sign,
            center_side,
        ))))
    }

    /// Intersect a circle centered on a selected normal with a parallel.
    /// Account for any known diagonal contact before isolating the remaining
    /// finite and incident roots. Test the original normal sheets and retain
    /// the selected parameters for replay. A zero projection can require a
    /// component decision. A missing center parameter is a topology error.
    /// A refused diagonal quotient blocks both reflected and ordinary
    /// incidence before a local-field fallback can replace the proof.
    /// Refusal of a candidate list, shared two-normal map or output list
    /// prevents publication of the entire batch. Individual mapped visits
    /// and polynomial coefficients allocate separately.
    pub(in crate::bezier_offset) fn selected_parallel_normal_parallel_intersections(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParallelIntersections2>> {
        let frame_parameter = self.selected_frame_parameter().ok_or_else(|| {
            CurveError::Topology(
                "the parallel-normal kernel received a frame without one center parameter".into(),
            )
        })?;
        let frame_parameter = decided!(
            promote_curve_region_bezier_parameter(&frame_parameter, policy)?,
            Ok
        );

        let center_parameter = match frame_parameter {
            BezierParameter2::Algebraic(parameter) => parameter,
            BezierParameter2::Exact(parameter) => {
                let polynomial = decided!(
                    BezierParameterPolynomial::try_new_power_basis_with_policy(
                        vec![-&parameter, Real::one()],
                        &CurveContext::STRICT,
                    )?,
                    Ok
                );
                let interval = decided!(
                    BezierParameterInterval::try_new_with_policy(
                        &parameter - Real::one(),
                        &parameter + Real::one(),
                        &CurveContext::STRICT,
                    )?,
                    Ok
                );
                decided!(
                    BezierAlgebraicParameter2::try_isolate_with_policy(
                        polynomial,
                        interval,
                        &CurveContext::STRICT,
                    )?,
                    Ok
                )
            }
        };
        let BezierSelectedParallelNormalCircleParallelSystem2 {
            incidence,
            squared_branch,
            circle,
            selected_half_plane,
            diameter,
            radius_squared_denominator,
            tangent_cross_source,
            tangent_dot_source,
            center_speed_squared,
            candidate_speed_squared,
        } = decided!(
            self.selected_parallel_normal_parallel_system(other, range, policy)?,
            Ok
        );

        // A selected round join centered on one analytic parallel and ending
        // on another parallel of the same source owns the diagonal contact
        // `candidate_parameter == center_parameter` by construction. Remove
        // that known root before asking the general selected-fiber isolator to
        // search the finite target range. This is the selected-normal analogue
        // of the rational-frame diagonal deflation below; without it a high-
        // multiplicity authored tangency can dominate unary regularization.
        let frame = self
            .data
            .frame
            .parallel_normal()
            .expect("the selected-normal kernel owns its frame");
        let diagonal_location = if other.source() == frame.center_support.source() {
            let start_distance = frame.center_support.distance() + self.radial_distance();
            let end_distance = frame.center_support.distance() - self.radial_distance();
            if compare_reals(other.distance(), &start_distance, policy)
                == Some(std::cmp::Ordering::Equal)
            {
                Some(BezierAlgebraicCuspSemicircleContactLocation2::Start)
            } else if compare_reals(other.distance(), &end_distance, policy)
                == Some(std::cmp::Ordering::Equal)
            {
                Some(BezierAlgebraicCuspSemicircleContactLocation2::End)
            } else {
                None
            }
        } else {
            None
        };
        // The squared incidence also contains the parallel at the negated
        // distance. When that reflected branch sits at the authored radial
        // separation, the same exact diagonal factor divides the incidence
        // and would otherwise remain a repeated root of every center fiber.
        let reflected_diagonal = diagonal_location.is_none()
            && incident.is_none()
            && other.source() == frame.center_support.source()
            && {
                let negated = -other.distance();
                [
                    frame.center_support.distance() + self.radial_distance(),
                    frame.center_support.distance() - self.radial_distance(),
                ]
                .iter()
                .any(|distance| {
                    compare_reals(&negated, distance, policy) == Some(std::cmp::Ordering::Equal)
                })
            };
        let mut deflated_candidates = None;
        if reflected_diagonal
            && let Some(residual) =
                decided!(deflate_bivariate_parameter_diagonal_exact(&incidence), Ok)
        {
            let residual = decided!(
                reduce_bivariate_in_selected_parameter(
                    residual,
                    &BezierParameter2::Algebraic(center_parameter.clone()),
                    policy,
                )?,
                Ok
            );
            // The diagonal root rejoins the candidates; the circle and
            // half-plane tests below decide whether it is a contact.
            deflated_candidates = decided!(
                selected_normal_deflated_diagonal_candidates(
                    &residual,
                    &center_parameter,
                    range,
                    policy,
                )?,
                Ok
            );
        }
        if let Some(location) = diagonal_location {
            // Equal-source parallels at the authored radial separation meet
            // the circle on the complete parameter diagonal, not merely at
            // this selected center fiber. Remove that global factor first:
            // exact multivariate division works over arbitrary `Real`
            // coefficients and therefore avoids constructing Q(alpha) when
            // the center polynomial itself has non-rational coefficients.
            let exact_diagonal =
                decided!(deflate_bivariate_parameter_diagonal_exact(&incidence), Ok);
            let residual = if let Some(residual) = exact_diagonal {
                residual
            } else {
                let report = deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter(
                    &incidence,
                    CurveResultantParameter::First,
                    &parameter_representation(&center_parameter, policy)?,
                    policy.predicate_policy(),
                );
                if report.certainty == PredicateCertainty::Approximate {
                    policy.observe_approximate_512();
                }
                match report.status {
                    AlgebraicFiberDiagonalDeflationStatus::StorageUnavailable => {
                        return Ok(Classification::Uncertain(
                            UncertaintyReason::StorageUnavailable,
                        ));
                    }
                    AlgebraicFiberDiagonalDeflationStatus::BudgetExhausted => {
                        return Ok(Classification::Uncertain(
                            UncertaintyReason::BudgetExhausted,
                        ));
                    }
                    AlgebraicFiberDiagonalDeflationStatus::Deflated => {
                        report.reduced_polynomial.ok_or_else(|| {
                            CurveError::Topology(
                                "deflated selected-normal diagonal did not retain its residual"
                                    .into(),
                            )
                        })?
                    }
                    AlgebraicFiberDiagonalDeflationStatus::NotARoot => {
                        return Err(CurveError::Topology(
                            "source-related selected-normal endpoint was not on its squared circle"
                                .into(),
                        ));
                    }
                    AlgebraicFiberDiagonalDeflationStatus::IdenticallyZeroFiber => {
                        incidence.clone()
                    }
                    AlgebraicFiberDiagonalDeflationStatus::InvalidEvidence => {
                        return Err(CurveError::InvalidBezierAlgebraicParameter);
                    }
                    AlgebraicFiberDiagonalDeflationStatus::UnsupportedCoefficient => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                    }
                    AlgebraicFiberDiagonalDeflationStatus::Undecided => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                    }
                }
            };
            let residual = decided!(
                reduce_bivariate_in_selected_parameter(
                    residual,
                    &BezierParameter2::Algebraic(center_parameter.clone()),
                    policy,
                )?,
                Ok
            );
            let search_range = range;
            let residual_is_rootless = incident.is_none()
                && decided!(
                    bivariate_fiber_has_strict_sign_certificate(
                        &residual,
                        &center_parameter,
                        search_range,
                        policy,
                    )?,
                    Ok
                );
            if residual_is_rootless {
                let parameter = BezierParameter2::Algebraic(center_parameter.clone());
                let inside = decided!(
                    CurveParameterDomain2::new(search_range, None)
                        .contains_finite_parameter(&parameter.clone().into(), policy)?,
                    Ok
                );
                let contacts = if inside {
                    decided!(
                        crate::storage::singleton(BezierAlgebraicCuspSemicircleParallelContact2 {
                            parallel_parameter: parameter,
                            tangent_cross_sign: Some(RealSign::Zero),
                            location,
                            correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
                        }),
                        Ok
                    )
                } else {
                    Vec::new()
                };
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-circle-parallel-kernel",
                    "selected-normal-diagonal-rootless",
                );
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                        contacts,
                        overlaps: Vec::new(),
                    },
                ));
            }
            if incident.is_none() {
                deflated_candidates = decided!(
                    selected_normal_deflated_diagonal_candidates(
                        &residual,
                        &center_parameter,
                        search_range,
                        policy,
                    )?,
                    Ok
                );
            }
        }
        let center = BezierParameter2::Algebraic(center_parameter.clone());
        let incidence = decided!(
            reduce_bivariate_in_selected_parameter(incidence, &center, policy)?,
            Ok
        );
        let circle = decided!(
            reduce_two_normal_expression_in_selected_parameter(circle, &center, policy)?,
            Ok
        );
        let squared_branch = decided!(
            reduce_radical_expression_in_selected_parameter(squared_branch, &center, policy)?,
            Ok
        );
        let selected_half_plane = decided!(
            reduce_radical_expression_in_selected_parameter(selected_half_plane, &center, policy,)?,
            Ok
        );
        let diameter = decided!(
            reduce_two_normal_expression_in_selected_parameter(diameter, &center, policy)?,
            Ok
        );
        let radius_squared_denominator = decided!(
            reduce_bivariate_in_selected_parameter(radius_squared_denominator, &center, policy,)?,
            Ok
        );
        let tangent_cross_source = decided!(
            reduce_radical_expression_in_selected_parameter(tangent_cross_source, &center, policy,)?,
            Ok
        );
        let tangent_dot_source = decided!(
            reduce_two_normal_expression_in_selected_parameter(
                tangent_dot_source,
                &center,
                policy,
            )?,
            Ok
        );
        let center_speed_squared = decided!(
            reduce_bivariate_in_selected_parameter(center_speed_squared, &center, policy)?,
            Ok
        );
        let candidate_speed_squared = decided!(
            reduce_bivariate_in_selected_parameter(candidate_speed_squared, &center, policy)?,
            Ok
        );
        let (mut projection_identically_zero, mut candidates) = match deflated_candidates {
            Some(candidates) => (false, candidates),
            None => match selected_fiber_parameters_in_range(
                &incidence,
                &center_parameter,
                range,
                policy,
            )? {
                Classification::Decided(Some(parameters)) => (false, parameters),
                Classification::Decided(None) => (true, Vec::new()),
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            },
        };
        if !projection_identically_zero && let Some(incident) = incident {
            match selected_fiber_parameters_on_incident_ray(
                &incidence,
                &center_parameter,
                &incident.anchor,
                incident.direction,
                incident.barrier.as_ref(),
                policy,
            )? {
                Classification::Decided(Some(exterior)) => {
                    for parameter in exterior {
                        match CurveParameterDomain2::new(range, None).contains_finite_parameter(
                            &CurveParameter2::from_selected_fiber(parameter.clone()),
                            policy,
                        )? {
                            Classification::Decided(true) => {}
                            Classification::Decided(false) => {
                                decided!(crate::storage::push(&mut candidates, parameter), Ok)
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                }
                Classification::Decided(None) => {
                    projection_identically_zero = true;
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        if projection_identically_zero {
            candidates = match selected_parallel_normal_positive_dimensional_projection(
                &circle,
                &squared_branch,
                &center_speed_squared,
                &candidate_speed_squared,
                &center_parameter,
                range,
                incident,
                policy,
            )? {
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::Candidates(candidates),
                ) => candidates,
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::AuthoredPolynomialCandidates {
                        parameters,
                        ..
                    },
                ) => parameters,
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::CoincidentCircleComponent,
                ) => {
                    return Ok(Classification::Decided(
                        BezierAlgebraicCuspSemicircleParallelIntersections2::CoincidentCircleComponent,
                    ));
                }
                Classification::Decided(
                    BezierSelectedParallelNormalPositiveProjection2::Degenerate,
                ) => {
                    return Ok(Classification::Decided(
                        BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
        }
        let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
        decided!(crate::policy::poll_work(), Ok);
        for candidate in candidates {
            let circle_sign = candidate.two_normal_sum_sign(
                &circle,
                &center_speed_squared,
                &candidate_speed_squared,
                policy,
            )?;
            match circle_sign {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let selected = decided!(
                candidate.radical_sum_sign(
                    &selected_half_plane,
                    &candidate_speed_squared,
                    policy,
                )?,
                Ok
            );
            let location = match selected {
                RealSign::Negative => continue,
                RealSign::Positive => BezierAlgebraicCuspSemicircleContactLocation2::Interior,
                RealSign::Zero => match candidate.two_normal_sum_sign(
                    &diameter,
                    &center_speed_squared,
                    &candidate_speed_squared,
                    policy,
                )? {
                    Classification::Decided(RealSign::Positive) => {
                        BezierAlgebraicCuspSemicircleContactLocation2::Start
                    }
                    Classification::Decided(RealSign::Negative) => {
                        BezierAlgebraicCuspSemicircleContactLocation2::End
                    }
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "a nonzero selected circle had an indeterminate two-normal endpoint"
                                .into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                },
            };
            let tangent_cross_source = decided!(
                candidate.radical_sum_sign(&tangent_cross_source, &center_speed_squared, policy,)?,
                Ok
            );
            let derivative_scale = decided!(
                other.parallel_derivative_scale_sign(
                    &CurveParameter2::from_selected_fiber(candidate.clone()),
                    policy,
                )?,
                Ok
            );
            let tangent_cross_sign = product_sign(tangent_cross_source, derivative_scale);
            retained.push((candidate, location, tangent_cross_sign));
        }
        let map = BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMap2 {
            data: crate::storage::share(
                BezierAlgebraicCuspSemicircleSelectedFiberParallelParameterMapData2 {
                    semicircle: self.clone(),
                    parallel: other.clone(),
                    diameter,
                    radius_squared_denominator,
                    tangent_cross_source,
                    tangent_dot_source,
                    center_speed_squared,
                    candidate_speed_squared,
                    policy: policy.retained_object_policy(),
                },
            )?,
        };
        let mut contacts = decided!(crate::storage::workspace(retained.len()), Ok);
        decided!(crate::policy::poll_work(), Ok);
        for (parameter, location, tangent_cross_sign) in retained {
            contacts.push(map.contact(parameter, location, tangent_cross_sign));
        }
        Ok(crate::policy::decided_after_work(
            BezierAlgebraicCuspSemicircleParallelIntersections2::SelectedFiber {
                contacts,
                overlaps: Vec::new(),
            },
        ))
    }

    /// Check the original radical relation and the selected half-plane at
    /// one supplied parallel parameter. Reject a point off the semicircle,
    /// distinguish its two ends by diameter sign and account for a reversal
    /// of the parallel when reporting the tangent cross sign.
    pub(in crate::bezier_offset) fn parallel_contact_at_certified_parameter(
        &self,
        other: &BezierParallel2,
        candidate: BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleParallelContact2>>> {
        let system = self.parallel_system(other)?;
        let reduce_expression = |expression| {
            reduce_algebraic_cusp_radical_expression(expression, self.cusp_parameter(), policy)
        };
        let circle = decided!(reduce_expression(system.circle)?, Ok);
        let selected_half_plane = decided!(reduce_expression(system.selected_half_plane)?, Ok);
        let diameter = decided!(reduce_expression(system.diameter_side)?, Ok);
        let speed_squared = decided!(
            reduce_algebraic_cusp_bivariate(system.speed_squared, self.cusp_parameter(), policy,)?,
            Ok
        );
        let tangent_cross_source = decided!(
            reduce_algebraic_cusp_bivariate(
                system.tangent_cross_source,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        let cusp_parameter = BezierParameter2::Algebraic(self.cusp_parameter().clone());
        let radical_sign = |expression: &BezierAlgebraicCuspTwoTermExpression2| {
            algebraic_cusp_independent_radical_sum_sign(
                expression,
                &speed_squared,
                &cusp_parameter,
                &candidate,
                policy,
            )
        };
        match radical_sign(&circle)? {
            Classification::Decided(RealSign::Zero) => {}
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {
                return Ok(Classification::Decided(None));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        let selected = decided!(radical_sign(&selected_half_plane)?, Ok);
        let location = match selected {
            RealSign::Negative => return Ok(Classification::Decided(None)),
            RealSign::Positive => BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            RealSign::Zero => match radical_sign(&diameter)? {
                Classification::Decided(RealSign::Positive) => {
                    BezierAlgebraicCuspSemicircleContactLocation2::Start
                }
                Classification::Decided(RealSign::Negative) => {
                    BezierAlgebraicCuspSemicircleContactLocation2::End
                }
                Classification::Decided(RealSign::Zero) => {
                    return Err(CurveError::Topology(
                        "a certified full-circle contact had an indeterminate diameter endpoint"
                            .into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            },
        };
        let source_cross = decided!(
            signed_bivariate_at_parameter_pair(
                &tangent_cross_source,
                &cusp_parameter,
                &candidate,
                policy,
            )?,
            Ok
        );
        let tangent_cross_sign = decided!(
            other.apply_parallel_derivative_scale_to_tangent_sign(
                Classification::Decided(source_cross),
                &candidate,
                None,
                policy,
            )?,
            Ok
        );
        Ok(Classification::Decided(Some(
            BezierAlgebraicCuspSemicircleParallelContact2 {
                parallel_parameter: candidate,
                tangent_cross_sign,
                location,
                correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Independent,
            },
        )))
    }

    /// Enumerates analytic-parallel candidates from only a represented center
    /// when the complete recursive tower would make the target resultant much
    /// larger. This is a schedule, not topology evidence: the retained
    /// recursive system replays incidence, half selection, and tangency for
    /// every returned parameter.
    fn represented_center_parallel_candidates(
        &self,
        system: &BezierRecursiveCircleTargetSystem2,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<Vec<BezierParameter2>>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(self.consume_frame_policy(policy)?, Ok);
        let domain = CurveParameterDomain2::new(
            range,
            incident.map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let schedule = if let Some(schedule) = system.represented_center_schedule.get() {
            schedule
        } else {
            let center = decided!(self.center_point_evidence(policy)?, Ok);
            let center = match decided!(
                optional_predicate(represented_point_evidence_coordinates(&center, policy)?),
                Ok
            ) {
                Some(coordinates) => coordinates.map(|coordinate| {
                    hypersolve::compact_algebraic_root_low_degree_witness(&coordinate)
                        .unwrap_or(coordinate)
                }),
                None => {
                    let Some(frame) = decided!(
                        optional_predicate(self.represented_circle_frame(policy)?),
                        Ok
                    ) else {
                        return Ok(Classification::Decided(None));
                    };
                    frame.center
                }
            };
            let common = decided!(self.represented_center_parallel_system(other, &center)?, Ok);
            let univariate = decided!(
                classification_after_work(selected_dense_last_axis_univariate(
                    &common.projection,
                    &common.sources,
                    policy,
                )?),
                Ok
            );
            let _ =
                system
                    .represented_center_schedule
                    .set(BezierRepresentedCenterParallelSchedule2 {
                        univariate,
                        unit_interval: OnceLock::new(),
                    });
            system
                .represented_center_schedule
                .get()
                .expect("a represented-center schedule was just retained")
        };
        let projected = selected_axis_parameters_in_domain(domain, policy, |domain| {
            let unit_interval = matches!(domain, SelectedThirdAxisDomain2::Finite(range) if range == &CurveParameterRange2::unit());
            if unit_interval && let Some(projected) = schedule.unit_interval.get() {
                return Ok(Classification::Decided(projected.clone()));
            }
            let projected = classification_after_work(isolate_selected_dense_last_axis_univariate(
                &schedule.univariate,
                domain,
                policy,
            )?);
            if unit_interval && let Classification::Decided(projected) = &projected {
                let _ = schedule.unit_interval.set(projected.clone());
            }
            Ok(projected)
        })?;
        Ok(classification_after_work(projected.map(
            |projection| match projection {
                BezierAlgebraicFiberProjection2::Parameters(candidates) => Some(candidates),
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate => None,
            },
        )))
    }

    /// For C=P(a)+d0*N(a), the point P(a)+d1*N(a) lies on this
    /// circle precisely when (d1-d0)^2=r^2. Reuse that source identity before
    /// adjoining a second copy of a and replaying a zero in their tensor field.
    /// A custom one-sided frame, unmatched source, or unproved positive
    /// speed leaves the general contact solver in charge. Work and storage
    /// failures must stop the caller before another incidence proof.
    pub(in crate::bezier_offset) fn retained_parallel_normal_contact(
        &self,
        other: &BezierParallel2,
        parameter: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<(CurveParameter2, Real)>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        let Some(frame) = self.data.frame.chord_normal() else {
            return Ok(Classification::Decided(None));
        };
        if !CurveContext::STRICT.accepts_retained_policy(frame.policy) {
            return Ok(Classification::Decided(None));
        }
        let CurvePoint2(CurvePointData2::AnalyticParallel(point)) = &frame.center else {
            return Ok(Classification::Decided(None));
        };
        let Some((center_parallel, center_parameter)) = point.native_parallel_evaluation() else {
            return Ok(Classification::Decided(None));
        };
        if center_parallel.source() != other.source() {
            return Ok(Classification::Decided(None));
        }
        policy.bounded_exact_predicate_pass(|| {
            let strict = policy.strict_counterpart();
            let distance = other.distance() - center_parallel.distance();
            if decided!(
                optional_predicate(crate::classify::classified_real_sign(
                    &(&distance * &distance - self.radial_distance() * self.radial_distance()),
                    &strict,
                )),
                Ok
            ) != Some(RealSign::Zero)
                || decided!(
                    optional_predicate(
                        center_parameter.same_value(&parameter.clone().into(), &strict)?
                    ),
                    Ok
                ) != Some(true)
            {
                return Ok(Classification::Decided(None));
            }
            let speed_squared = parallel_speed_squared_polynomial(other.differential()?)?;
            if decided!(
                optional_predicate(signed_coefficients_at_parameter(
                    &speed_squared,
                    parameter,
                    &strict
                )?),
                Ok
            ) != Some(RealSign::Positive)
            {
                return Ok(Classification::Decided(None));
            }
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-circle-parallel-kernel",
                "retained-source-normal",
            );
            Ok(Classification::Decided(Some((center_parameter, distance))))
        })
    }

    /// At a certified source-normal contact, the circle's half-plane and
    /// diameter predicates are tangent cross/dot signs. Their positive speed
    /// denominators cancel, so no Cartesian contact coordinates are needed.
    pub(in crate::bezier_offset) fn retained_parallel_normal_contact_location(
        &self,
        other: &BezierParallel2,
        parameter: &CurveParameter2,
        distance: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleContactLocation2>>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(self.consume_frame_policy(policy)?, Ok);
        let frame = self
            .data
            .frame
            .chord_normal()
            .expect("a retained normal contact owns its chord frame");
        let radial_product = self.radial_distance() * distance;
        let half = frame
            .anchor
            .tangent_cross_dot_parallel_source_linear_combination_sign(
                other,
                parameter,
                &(&self.turn_sign() * &radial_product),
                &Real::zero(),
                policy,
            )?;
        Ok(match half {
            Classification::Decided(RealSign::Negative) => Classification::Decided(None),
            Classification::Decided(RealSign::Positive) => Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleContactLocation2::Interior,
            )),
            Classification::Decided(RealSign::Zero) => {
                match frame
                    .anchor
                    .tangent_cross_dot_parallel_source_linear_combination_sign(
                        other,
                        parameter,
                        &Real::zero(),
                        &radial_product,
                        policy,
                    )? {
                    Classification::Decided(RealSign::Positive) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::Start,
                    )),
                    Classification::Decided(RealSign::Negative) => Classification::Decided(Some(
                        BezierAlgebraicCuspSemicircleContactLocation2::End,
                    )),
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "a regular source-normal contact lost its radial direction".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => Classification::Uncertain(reason),
                }
            }
            Classification::Uncertain(reason) => Classification::Uncertain(reason),
        })
    }

    /// Isolate finite and incident contacts for a recursively defined
    /// frame. Reuse an exact center when available and resolve angular
    /// and tangent relations in the retained system. A coincident component
    /// and a degenerate projection remain distinct from isolated contacts.
    pub(in crate::bezier_offset) fn recursive_circle_parallel_intersections(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParallelIntersections2>> {
        let domain = CurveParameterDomain2::new(
            range,
            incident.map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let system = decided!(self.recursive_circle_parallel_system(other, policy)?, Ok);
        // A recursively retained frame can still prove that its center is an
        // exact point (for example, after two unrelated circle contacts
        // cancel to a rational center). In that case the ordinary analytic
        // parallel/circle eliminant is the minimal exact authority: it has no
        // recursive source axes and replays the authored normal sheet before
        // returning candidates. Keep the recursive system only for angular
        // and tangent topology at those certified parameters.
        let exact_center_candidates = if let Some(center) = decided!(self.exact_center(policy)?, Ok)
        {
            let radius_squared = self.radial_distance() * self.radial_distance();
            let candidates = (|| {
                let mut candidates = decided!(
                    other.circle_incidence(&center, &radius_squared, range, &[], policy)?,
                    Ok
                );
                if let Some(incident) = incident {
                    let exterior = decided!(
                        other.circle_incidence_on_incident_ray(
                            &center,
                            &radius_squared,
                            incident,
                            policy,
                        )?,
                        Ok
                    );
                    for (parameter, crossing) in exterior {
                        if !decided!(
                            domain.contains_finite_parameter(&parameter.clone().into(), policy)?,
                            Ok
                        ) {
                            candidates.push((parameter, crossing));
                        }
                    }
                }
                Ok::<_, CurveError>(Classification::Decided(candidates))
            })()?;
            decided!(optional_predicate(candidates), Ok)
        } else {
            None
        };
        // A chord-normal center is already retained in the imported field.
        // The selected-radial projection schedule can instead cancel a deeper
        // circle-pair dependency, so retain that existing optional schedule.
        let represented_center_candidates =
            if exact_center_candidates.is_none() && self.uses_selected_radial_frame() {
                decided!(
                    optional_specialization(self.represented_center_parallel_candidates(
                        &system, other, range, incident, policy
                    )?),
                    Ok
                )
            } else {
                None
            };
        let (candidates, transverse_projection, direct_pair_candidates, incidence_certified) =
            if let Some(candidates) = exact_center_candidates {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-circle-parallel-kernel",
                    "recursive-exact-center",
                );
                (candidates, false, false, true)
            } else if let Some(candidates) = represented_center_candidates {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-circle-parallel-kernel",
                    "recursive-represented-center-schedule",
                );
                (
                    candidates
                        .into_iter()
                        .map(|parameter| (parameter, None))
                        .collect(),
                    true,
                    false,
                    false,
                )
            } else {
                let (parameters, transverse, direct, certified) = match system
                    .incidence_parameters_with_incident_domain(domain, policy)?
                {
                    Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                        parameters,
                    )) => (
                        parameters,
                        true,
                        system.direct_pair_fast_path.is_some(),
                        false,
                    ),
                    Classification::Decided(BezierAlgebraicFiberProjection2::IdenticallyZero) => {
                        let sample = strict_sample_for_parallel_domain(range, incident, policy)?;
                        let sample = match sample {
                            Classification::Decided(sample) => BezierParameter2::Exact(sample),
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        };
                        let evaluation = match system.candidate_evaluation(&sample, policy)? {
                            Classification::Decided(Some(evaluation)) => evaluation,
                            Classification::Decided(None) => {
                                return Ok(Classification::Decided(
                                    BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                                ));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        };
                        match system.expression_sign_with_evaluation(
                            &system.circle,
                            &evaluation,
                            policy,
                        )? {
                            Classification::Decided(RealSign::Zero) => {
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "recursive-circle-parallel-degenerate",
                                    "coincident-circle",
                                );
                                return Ok(Classification::Decided(
                                    BezierAlgebraicCuspSemicircleParallelIntersections2::CoincidentCircleComponent,
                                ));
                            }
                            Classification::Decided(RealSign::Negative | RealSign::Positive) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }

                        // An identically zero norm may belong to the opposite target
                        // speed sheet. Geometric roots on the authored sheet then
                        // occur only where both unsquared terms vanish. Enumerate one
                        // residual term and replay the complete expression below.
                        let radical_projection = decided!(
                            Classification::from(
                                system.projected_polynomial(&system.circle.radical)
                            ),
                            Ok
                        );
                        match system.parameters_with_incident_domain(
                            &radical_projection,
                            domain,
                            policy,
                        )? {
                            Classification::Decided(
                                BezierAlgebraicFiberProjection2::Parameters(parameters),
                            ) => (parameters, false, false, false),
                            Classification::Decided(
                                BezierAlgebraicFiberProjection2::IdenticallyZero,
                            ) => {
                                let Some(rational_projection) = decided!(
                                    optional_recursive_image(
                                        system.projected_polynomial(&system.circle.rational)
                                    ),
                                    Ok
                                ) else {
                                    return Ok(Classification::Uncertain(
                                        UncertaintyReason::Unsupported,
                                    ));
                                };
                                match system.parameters_with_incident_domain(
                                    &rational_projection,
                                    domain,
                                    policy,
                                )? {
                                    Classification::Decided(
                                        BezierAlgebraicFiberProjection2::Parameters(parameters),
                                    ) => (parameters, false, false, false),
                                    Classification::Decided(
                                        BezierAlgebraicFiberProjection2::IdenticallyZero
                                        | BezierAlgebraicFiberProjection2::Degenerate,
                                    ) => {
                                        return Ok(Classification::Decided(
                                            BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                                        ));
                                    }
                                    Classification::Uncertain(reason) => {
                                        return Ok(Classification::Uncertain(reason));
                                    }
                                }
                            }
                            Classification::Decided(
                                BezierAlgebraicFiberProjection2::Degenerate,
                            ) => {
                                return Ok(Classification::Decided(
                                    BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                                ));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    Classification::Decided(BezierAlgebraicFiberProjection2::Degenerate) => {
                        return Ok(Classification::Decided(
                            BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                (
                    parameters
                        .into_iter()
                        .map(|parameter| (parameter, None))
                        .collect(),
                    transverse,
                    direct,
                    certified,
                )
            };
        let mut contacts = Vec::with_capacity(candidates.len());
        for (mut candidate, radial_crossing_sign) in candidates {
            if direct_pair_candidates {
                let fast = system
                    .direct_pair_fast_path
                    .as_ref()
                    .expect("direct pair candidates retain their fast backend");
                match fast.target_is_regular(&candidate, policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                let location = match fast.contact_location(&candidate, policy)? {
                    Classification::Decided(Some(location)) => location,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                let source_cross = decided!(
                    fast.pair_expression_sign(&fast.tangent_cross_source, &candidate, policy,)?,
                    Ok
                );
                let tangent_cross_sign = decided!(
                    other.apply_parallel_derivative_scale_to_tangent_sign(
                        Classification::Decided(source_cross),
                        &candidate,
                        None,
                        policy,
                    )?,
                    Ok
                );
                contacts.push(BezierAlgebraicCuspSemicircleParallelContact2 {
                    parallel_parameter: candidate,
                    tangent_cross_sign,
                    location,
                    correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
                });
                continue;
            }
            let normal_contact = decided!(
                self.retained_parallel_normal_contact(other, &candidate, policy)?,
                Ok
            );
            if let Some((parameter, _)) = &normal_contact
                && let Some(native) = parameter.as_bezier_parameter()
            {
                candidate = native.clone();
            }
            let incidence_certified = incidence_certified || normal_contact.is_some();
            let interval_incidence = if !incidence_certified && transverse_projection {
                system.expression_root_by_interval(&system.circle, &candidate)?
            } else {
                None
            };
            if !incidence_certified && interval_incidence == Some(false) {
                continue;
            }
            let normal_location = if let Some((parameter, distance)) = &normal_contact {
                decided!(
                    optional_predicate(self.retained_parallel_normal_contact_location(
                        other, parameter, distance, policy
                    )?),
                    Ok
                )
            } else {
                None
            };
            let interval_location = match normal_location {
                Some(location) => Some(location),
                None => system.contact_location_by_interval(&candidate)?,
            };
            if interval_location == Some(None) {
                continue;
            }
            // d|Q-C|²/dt has the sign of (Q-C) dot Q'. A circle
            // tangent is turn*J(Q-C), so its cross with Q' has the opposite
            // turn times that already-certified sign. It includes the
            // target's derivative scale and must not apply that scale twice.
            let certified_cross = radial_crossing_sign.map(|sign| {
                product_sign(
                    sign,
                    if self.data.clockwise {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    },
                )
            });
            let interval_cross = if certified_cross.is_some() {
                None
            } else if normal_contact.is_some() {
                Some(RealSign::Zero)
            } else {
                system.polynomial_interval_sign(&system.tangent_cross_source, &candidate)?
            };
            let needs_incidence_replay = !incidence_certified && interval_incidence != Some(true);
            let evaluation = if needs_incidence_replay
                || interval_location.is_none()
                || (certified_cross.is_none() && interval_cross.is_none())
            {
                match system.candidate_evaluation(&candidate, policy)? {
                    Classification::Decided(Some(evaluation)) => Some(evaluation),
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            } else {
                None
            };
            if needs_incidence_replay {
                match system.expression_sign_with_evaluation(
                    &system.circle,
                    evaluation
                        .as_ref()
                        .expect("an uncertified recursive incidence retains its evaluation"),
                    policy,
                )? {
                    Classification::Decided(RealSign::Zero) => {}
                    Classification::Decided(RealSign::Negative | RealSign::Positive) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            let location = if let Some(Some(location)) = interval_location {
                location
            } else {
                match system.contact_location_with_evaluation(
                    evaluation
                        .as_ref()
                        .expect("an uncertified recursive location retains its evaluation"),
                    policy,
                )? {
                    Classification::Decided(Some(location)) => location,
                    Classification::Decided(None) => continue,
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            };
            let tangent_cross_sign = if let Some(sign) = certified_cross {
                Some(sign)
            } else {
                let source_cross = if let Some(sign) = interval_cross {
                    sign
                } else {
                    match system.polynomial_sign_with_evaluation(
                        &system.tangent_cross_source,
                        evaluation
                            .as_ref()
                            .expect("an uncertified recursive tangent retains its evaluation"),
                        policy,
                    )? {
                        Classification::Decided(sign) => sign,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                };
                decided!(
                    other.apply_parallel_derivative_scale_to_tangent_sign(
                        Classification::Decided(source_cross),
                        &candidate,
                        None,
                        policy,
                    )?,
                    Ok
                )
            };
            contacts.push(BezierAlgebraicCuspSemicircleParallelContact2 {
                parallel_parameter: candidate,
                tangent_cross_sign,
                location,
                correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
            });
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-circle-parallel-kernel",
            "recursive-quadratic",
        );
        Ok(Classification::Decided(
            BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                contacts,
                overlaps: Vec::new(),
            },
        ))
    }

    /// Use the represented circle frame and the target’s exact parameter
    /// domain to isolate and classify parallel contacts. Check the normal
    /// sheet before accepting a whole circle component. An unresolved
    /// projection cannot certify that the domain is disjoint.
    pub(in crate::bezier_offset) fn represented_parallel_intersections(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParallelIntersections2>> {
        let domain = CurveParameterDomain2::new(
            range,
            incident.map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let system = match self.represented_parallel_system(other, policy)? {
            Classification::Decided(system) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-circle-parallel-system",
                    "constructed",
                );
                system
            }
            Classification::Uncertain(reason) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-circle-parallel-system",
                    match reason {
                        UncertaintyReason::StorageUnavailable => "storage-unavailable",
                        UncertaintyReason::BudgetExhausted => "budget-exhausted",
                        UncertaintyReason::Unsupported => "unsupported",
                        UncertaintyReason::Predicate => "predicate",
                        UncertaintyReason::Ordering => "ordering",
                        UncertaintyReason::RealSign => "real-sign",
                        UncertaintyReason::Boundary => "boundary",
                    },
                );
                return Ok(Classification::Uncertain(reason));
            }
        };
        let projection = decided!(
            system.parameters_with_incident_domain(&system.projection, domain, policy)?,
            Ok
        );
        let mut candidates = match projection {
            BezierAlgebraicFiberProjection2::Parameters(parameters) => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-circle-parallel-projection",
                    "finite-parameters",
                );
                parameters
            }
            BezierAlgebraicFiberProjection2::IdenticallyZero => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-circle-parallel-projection",
                    "identically-zero",
                );
                let sample = strict_sample_for_parallel_domain(range, incident, policy)?;
                let sample = match sample {
                    Classification::Decided(sample) => BezierParameter2::Exact(sample),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
                match system.target_is_regular(&sample, policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "represented-circle-parallel-degenerate",
                            "irregular-sample",
                        );
                        return Ok(Classification::Decided(
                            BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
                match system.expression_sign(&system.circle, &sample, policy)? {
                    Classification::Decided(RealSign::Zero) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "represented-circle-parallel-degenerate",
                            "coincident-circle",
                        );
                        return Ok(Classification::Decided(
                            BezierAlgebraicCuspSemicircleParallelIntersections2::CoincidentCircleComponent,
                        ));
                    }
                    Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }

                // The squared norm can vanish identically on the conjugate
                // target-speed sheet. On the authored sheet only common zeros
                // of its rational and radical terms remain geometric.
                let first = decided!(
                    system.parameters_with_incident_domain(
                        &system.circle.radical,
                        domain,
                        policy,
                    )?,
                    Ok
                );
                match first {
                    BezierAlgebraicFiberProjection2::Parameters(parameters) => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "represented-circle-parallel-residual",
                            "radical-parameters",
                        );
                        parameters
                    }
                    BezierAlgebraicFiberProjection2::IdenticallyZero => {
                        match system.parameters_with_incident_domain(
                            &system.circle.rational,
                            domain,
                            policy,
                        )? {
                            Classification::Decided(
                                BezierAlgebraicFiberProjection2::Parameters(parameters),
                            ) => {
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "represented-circle-parallel-residual",
                                    "rational-parameters",
                                );
                                parameters
                            }
                            Classification::Decided(
                                BezierAlgebraicFiberProjection2::IdenticallyZero
                                | BezierAlgebraicFiberProjection2::Degenerate,
                            ) => {
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "represented-circle-parallel-degenerate",
                                    "both-residual-terms-degenerate",
                                );
                                return Ok(Classification::Decided(
                                    BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                                ));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    BezierAlgebraicFiberProjection2::Degenerate => {
                        #[cfg(feature = "dispatch-trace")]
                        hyperreal::dispatch_trace::record(
                            "hypercurve",
                            "represented-circle-parallel-degenerate",
                            "radical-term-degenerate",
                        );
                        return Ok(Classification::Decided(
                            BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                        ));
                    }
                }
            }
            BezierAlgebraicFiberProjection2::Degenerate => {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-circle-parallel-projection",
                    "degenerate",
                );
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                ));
            }
        };
        let mut contacts = Vec::with_capacity(candidates.len());
        for candidate in candidates.drain(..) {
            match system.target_is_regular(&candidate, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            match system.expression_sign(&system.circle, &candidate, policy)? {
                Classification::Decided(RealSign::Zero) => {}
                Classification::Decided(RealSign::Positive | RealSign::Negative) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let location = match system.contact_location(&candidate, policy)? {
                Classification::Decided(Some(location)) => location,
                Classification::Decided(None) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let source_cross = decided!(
                system.tangent_cross_dot_source_sign(
                    &candidate,
                    &Real::one(),
                    &Real::zero(),
                    policy,
                )?,
                Ok
            );
            let tangent_cross_sign = decided!(
                other.apply_parallel_derivative_scale_to_tangent_sign(
                    Classification::Decided(source_cross),
                    &candidate,
                    None,
                    policy,
                )?,
                Ok
            );
            contacts.push(BezierAlgebraicCuspSemicircleParallelContact2 {
                parallel_parameter: candidate,
                tangent_cross_sign,
                location,
                correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
            });
        }
        Ok(Classification::Decided(
            BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                contacts,
                overlaps: Vec::new(),
            },
        ))
    }

    /// Adapt an exact rational image with unchanged parameter to a finite
    /// parallel query. Clip mapped overlaps and remove contacts they cover.
    /// Pass selected-fiber results through. Degenerate projection or
    /// geometric uncertainty in the initial query permits analytic replay.
    /// A work or storage refusal stops both paths before publication.
    pub(in crate::bezier_offset) fn finite_parallel_intersections_from_rational_component(
        &self,
        curve: &RationalBezier2,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleParallelIntersections2>>>
    {
        let active = range;
        let initial = decided!(
            optional_predicate(self.rational_intersections(curve, active, policy)?),
            Ok
        );
        Ok(match initial {
            Some(BezierAlgebraicCuspSemicircleRationalIntersections2::Mapped {
                contacts,
                overlaps,
            }) => {
                let mut retained = decided!(crate::storage::workspace(contacts.len()), Ok);
                for contact in contacts {
                    let parallel_parameter = decided!(
                        promote_curve_region_bezier_parameter(&contact.other_parameter, policy,)?,
                        Ok
                    );
                    retained.push(BezierAlgebraicCuspSemicircleParallelContact2 {
                        parallel_parameter,
                        tangent_cross_sign: Some(contact.tangent_cross_sign),
                        location: contact.location,
                        correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
                    });
                }
                let overlaps = {
                    let original_contacts = retained.len();
                    let mut clipped = decided!(crate::storage::workspace(overlaps.len()), Ok);
                    for overlap in overlaps {
                        let source =
                            crate::curve_intersection::CurveCircleOverlap2::Mapped(overlap.clone());
                        let (circle_range, _) = source.parameter_ranges();
                        match source.clipped_ranges(&circle_range, active, policy)? {
                            Classification::Decided(Some((circle, other))) => {
                                let [start, end] = decided!(other.ordered_endpoints(policy)?, Ok);
                                clipped.push(BezierAlgebraicCuspSemicircleMappedOverlap2 {
                                    other_range: CurveParameterRange2::new_validated(
                                        start.clone(),
                                        end.clone(),
                                    ),
                                    cusp_start: circle
                                        .start()
                                        .as_algebraic_cusp()
                                        .ok_or(CurveError::InvalidCurveParameter)?
                                        .clone(),
                                    cusp_end: circle
                                        .end()
                                        .as_algebraic_cusp()
                                        .ok_or(CurveError::InvalidCurveParameter)?
                                        .clone(),
                                    ..overlap
                                });
                            }
                            Classification::Decided(None) => {
                                let pair = decided!(
                                    source.singleton_contact(&circle_range, active, policy,)?,
                                    Ok
                                );
                                if let Some([circle, other]) = pair {
                                    let parameter = circle
                                        .as_algebraic_cusp()
                                        .ok_or(CurveError::InvalidCurveParameter)?
                                        .clone();
                                    let location = match &parameter {
                                        BezierAlgebraicCuspSemicircleParameter2::Exact(value)
                                            if value == &Real::zero() =>
                                        {
                                            BezierAlgebraicCuspSemicircleContactLocation2::Start
                                        }
                                        BezierAlgebraicCuspSemicircleParameter2::Exact(value)
                                            if value == &Real::one() =>
                                        {
                                            BezierAlgebraicCuspSemicircleContactLocation2::End
                                        }
                                        _ => {
                                            BezierAlgebraicCuspSemicircleContactLocation2::Interior
                                        }
                                    };
                                    let parallel_parameter = decided!(
                                        policy.strict_predicate_pass(|| {
                                            other.promoted_bezier_parameter_complete(policy)
                                        })?,
                                        Ok
                                    );
                                    let contact = BezierAlgebraicCuspSemicircleParallelContact2 {
                                        parallel_parameter,
                                        tangent_cross_sign: Some(RealSign::Zero),
                                        location,
                                        correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Retained(parameter),
                                    };
                                    decided!(crate::storage::push(&mut retained, contact), Ok);
                                }
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    // A neighboring monotone cell can own the same clipped
                    // endpoint. Keep one parameter visit, and let positive
                    // cells own their boundaries as in the component publisher.
                    let mut index = original_contacts;
                    while index < retained.len() {
                        let contact = &retained[index];
                        let mut covered = false;
                        for overlap in &clipped {
                            match CurveParameterDomain2::new(overlap.other_range(), None)
                                .contains_finite_parameter(
                                    &contact.parallel_parameter.clone().into(),
                                    policy,
                                )? {
                                Classification::Decided(true) => {
                                    covered = true;
                                    break;
                                }
                                Classification::Decided(false) => {}
                                Classification::Uncertain(reason) => {
                                    return Ok(Classification::Uncertain(reason));
                                }
                            }
                        }
                        if !covered {
                            for existing in &retained[..index] {
                                match contact
                                    .parallel_parameter
                                    .same_value(&existing.parallel_parameter, policy)?
                                {
                                    Classification::Decided(true) => {
                                        covered = true;
                                        break;
                                    }
                                    Classification::Decided(false) => {}
                                    Classification::Uncertain(reason) => {
                                        return Ok(Classification::Uncertain(reason));
                                    }
                                }
                            }
                        }
                        if covered {
                            retained.swap_remove(index);
                        } else {
                            index += 1;
                        }
                    }
                    clipped
                };
                Classification::Decided(Some(
                    BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                        contacts: retained,
                        overlaps,
                    },
                ))
            }
            Some(BezierAlgebraicCuspSemicircleRationalIntersections2::SelectedFiber {
                contacts,
                overlaps,
            }) => Classification::Decided(Some(
                BezierAlgebraicCuspSemicircleParallelIntersections2::SelectedFiber {
                    contacts,
                    overlaps,
                },
            )),
            Some(BezierAlgebraicCuspSemicircleRationalIntersections2::DegenerateProjection)
            | None => Classification::Decided(None),
        })
    }

    /// Reuses the authoritative circle/chord kernel for an analytic parallel
    /// whose exact rational image is affine in the same source parameter.
    /// The adapter performs no scalar globalization: each line coordinate is
    /// published in the contact point's existing recursive field.
    pub(in crate::bezier_offset) fn exact_linear_parallel_intersections(
        &self,
        curve: &RationalBezier2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierAlgebraicCuspSemicircleParallelIntersections2>>>
    {
        let Some(line) = curve.exact_linear_parameterization_line() else {
            return Ok(Classification::Decided(None));
        };
        let Some(chord) = decided!(
            optional_predicate(BezierAlgebraicChord2::try_new(
                CurvePoint2::from(line.start().clone()),
                CurvePoint2::from(line.end().clone()),
                policy,
            )?),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let Some(contacts) = decided!(
            optional_predicate(self.chord_intersections_prefer_exact_line(&chord, false, policy)?),
            Ok
        ) else {
            return Ok(Classification::Decided(None));
        };
        let mut retained = Vec::with_capacity(contacts.len());
        for contact in contacts {
            let Some(other_parameter) = decided!(
                optional_predicate(contact.chord_parameter.exact_line_curve_parameter(policy)?),
                Ok
            ) else {
                return Ok(Classification::Decided(None));
            };
            let in_range = CurveParameterDomain2::new(range, None)
                .contains_finite_parameter(&other_parameter, policy)?;
            let in_incident = match incident {
                Some(incident) => {
                    incident.contains_extension_parameter(&other_parameter, policy)?
                }
                None => Classification::Decided(false),
            };
            match (in_range, in_incident) {
                (Classification::Decided(true), _) | (_, Classification::Decided(true)) => {}
                (Classification::Decided(false), Classification::Decided(false)) => continue,
                (Classification::Uncertain(reason), _) | (_, Classification::Uncertain(reason)) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let (tangent_dot_sign, circle_side_of_parallel) =
                if contact.tangent_cross_sign == RealSign::Zero {
                    match contact.tangent_topology(self, &chord, policy)? {
                        Classification::Decided(Some((dot, side))) => (dot, Some(side)),
                        Classification::Decided(None) => {
                            unreachable!("a zero-cross contact is tangent")
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                } else {
                    match contact.tangent_dot_sign(self, &chord, policy)? {
                        Classification::Decided(dot) => (dot, None),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                };
            retained.push(BezierAlgebraicCuspSemicircleRetainedParallelContact2 {
                retained: contact,
                other_parameter,
                tangent_dot_sign,
                circle_side_of_parallel,
            });
        }
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "algebraic-circle-parallel-kernel",
            "exact-linear-chord-authority",
        );
        Ok(Classification::Decided(Some(
            BezierAlgebraicCuspSemicircleParallelIntersections2::RetainedContacts(retained),
        )))
    }

    /// Finds a canonical source scalar that is exactly the retained cusp root.
    ///
    /// A separately authored analytic carrier can encode the same algebraic
    /// translation as a canonical [`Real`] coefficient. Keeping that value as
    /// an unrelated base-field constant makes the selected quotient ring
    /// reducible over its own coefficient field. A STRICT equality proof lets
    /// the common projection specialize the selected axis first, without
    /// flattening any unproved root or changing the published cusp authority.
    pub(in crate::bezier_offset) fn parallel_source_cusp_witness(
        &self,
        other: &BezierParallel2,
    ) -> CurveResult<Option<Real>> {
        let selected = BezierParameter2::Algebraic(self.cusp_parameter().clone());
        let matches_selected = |candidate: Real| -> CurveResult<bool> {
            Ok(
                selected.same_value(&BezierParameter2::Exact(candidate), &CurveContext::STRICT)?
                    == Classification::Decided(true),
            )
        };
        for parameter in [Real::zero(), Real::one()] {
            let Classification::Decided(point) =
                other.source_point_at(&parameter, &CurveContext::STRICT)
            else {
                continue;
            };
            for coordinate in [point.x(), point.y()] {
                if coordinate.exact_rational_ref().is_some() {
                    continue;
                }
                for candidate in [coordinate.clone(), -coordinate.clone()] {
                    if matches_selected(candidate.clone())? {
                        return Ok(Some(candidate));
                    }
                }
            }
        }

        let source = other.source_power_basis()?;
        for coefficient in source
            .x_numerator
            .iter()
            .chain(source.y_numerator)
            .chain(source.weight.into_iter().flatten())
            .chain(std::iter::once(other.distance()))
        {
            if coefficient.exact_rational_ref().is_some() {
                continue;
            }
            for candidate in [coefficient.clone(), -coefficient.clone()] {
                if matches_selected(candidate.clone())? {
                    return Ok(Some(candidate));
                }
            }
        }
        Ok(None)
    }

    /// Intersects the exact finite parallel range and its optional regular
    /// incident extension with this selected circle. All projection, bounds
    /// and normal-sheet decisions consume the retained finite domain.
    pub(crate) fn parallel_intersections(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParallelIntersections2>> {
        crate::policy::classify_result_with_work(|| {
            decided!(self.consume_frame_policy(policy)?, Ok);
            selected_fiber::with_admitted_fibers(range, None, policy, || {
                self.admitted_parallel_intersections(other, range, incident, policy)
            })
        })
    }

    /// Solve on the admitted finite range, retaining its boundaries in
    /// the resulting maps even when a local sign query promotes a scalar.
    /// Undo a source reversal in the owned contact lists. Complementing a
    /// selected boundary can fail, in which case no partial list escapes.
    fn admitted_parallel_intersections(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        incident: Option<&BezierParallelIncidentDomain2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParallelIntersections2>> {
        let frame_parallel = self.source_parallel();
        let same_source =
            frame_parallel.is_some_and(|parallel| other.source() == parallel.source());
        let normalize_source_reversal = !self.uses_selected_parallel_normal_frame();
        if normalize_source_reversal
            && let Some(frame_parallel) = frame_parallel
            && !same_source
            && other.source().is_reversal_of(frame_parallel.source())
        {
            let normalized = other.reversed()?;
            let normalized_range = CurveParameterRange2::new_validated(
                range
                    .end()
                    .unit_complement()?
                    .ok_or(CurveError::InvalidCurveParameter)?,
                range
                    .start()
                    .unit_complement()?
                    .ok_or(CurveError::InvalidCurveParameter)?,
            );
            let normalized_incident = incident
                .map(BezierParallelIncidentDomain2::reversed)
                .transpose()?;
            let mut intersections = decided!(
                self.parallel_intersections(
                    &normalized,
                    &normalized_range,
                    normalized_incident.as_ref(),
                    policy,
                )?,
                Ok
            );
            use crate::rational_bezier_general::negated_real_sign;
            use BezierAlgebraicCuspSemicircleParallelIntersections2 as Hits;
            match &mut intersections {
                Hits::Mapped { contacts, overlaps } => {
                    for contact in contacts {
                        contact.parallel_parameter =
                            contact.parallel_parameter.unit_complement()?;
                        contact.tangent_cross_sign =
                            contact.tangent_cross_sign.map(negated_real_sign);
                    }
                    for overlap in overlaps {
                        let range = overlap.other_range();
                        overlap.other_range = CurveParameterRange2::new_validated(
                            range
                                .end()
                                .unit_complement()?
                                .ok_or(CurveError::InvalidCurveParameter)?,
                            range
                                .start()
                                .unit_complement()?
                                .ok_or(CurveError::InvalidCurveParameter)?,
                        );
                        overlap.orientation = match overlap.orientation {
                            CurveOverlapOrientation2::Same => CurveOverlapOrientation2::Reversed,
                            CurveOverlapOrientation2::Reversed => CurveOverlapOrientation2::Same,
                        };
                        overlap.map_reversed = !overlap.map_reversed;
                    }
                }
                Hits::SelectedFiber { .. } => {
                    unreachable!("rational-frame source reversal produced selected-fiber evidence")
                }
                Hits::RetainedContacts(contacts) => {
                    use crate::classify::LineSide;
                    for contact in contacts {
                        contact.other_parameter = contact
                            .other_parameter
                            .unit_complement()?
                            .ok_or(CurveError::InvalidCurveParameter)?;
                        contact.retained.tangent_cross_sign =
                            negated_real_sign(contact.retained.tangent_cross_sign);
                        contact.tangent_dot_sign = negated_real_sign(contact.tangent_dot_sign);
                        contact.circle_side_of_parallel =
                            contact.circle_side_of_parallel.map(|side| match side {
                                LineSide::Left => LineSide::Right,
                                LineSide::Right => LineSide::Left,
                                LineSide::On => LineSide::On,
                            });
                    }
                }
                Hits::CoincidentCircleComponent | Hits::DegenerateProjection => {}
            }
            return Ok(Classification::Decided(intersections));
        }
        let domain = CurveParameterDomain2::new(
            range,
            incident.map(BezierParallelIncidentDomain2::parameter_ray),
        );
        let rational_component = policy.bounded_exact_predicate_pass(|| {
            if incident.is_some() {
                other
                    .rational_parallel_components_in_domains([domain], policy)
                    .map(|result| result.map(|curves| curves.map(|[curve]| curve)))
            } else {
                other
                    .exact_rational_parallel_component_on_regular_range(range, policy)
                    .map(|result| {
                        result.map(|component| component.map(|component| component.curve().clone()))
                    })
            }
        })?;
        let rational_component = decided!(
            crate::policy::optional_specialization(rational_component),
            Ok
        );
        if let Some(curve) = &rational_component
            && let Some(intersections) = decided!(
                optional_specialization(
                    self.exact_linear_parallel_intersections(curve, range, incident, policy)?
                ),
                Ok
            )
        {
            return Ok(Classification::Decided(intersections));
        }
        // These legacy native accelerators prove only the unit chart. A
        // finite exterior request proceeds through the common domain kernel.
        let unit = CurveParameterRange2::unit();
        let native_range = decided!(
            crate::policy::optional_coordinate_proof(
                CurveParameterDomain2::new(&unit, None).contains_finite_range(range, policy)
            ),
            Ok
        ) == Some(true);
        if self.data.frame.rational().is_some()
            && let (Some(incident), Some(center)) =
                (incident, decided!(self.exact_center(policy)?, Ok))
        {
            let radius_squared = self.radial_distance() * self.radial_distance();
            let finite = other.circle_incidence(&center, &radius_squared, range, &[], policy)?;
            let exterior = other.circle_incidence_on_incident_ray(
                &center,
                &radius_squared,
                incident,
                policy,
            )?;
            if let (Some(finite), Some(exterior)) = (
                decided!(optional_predicate(finite), Ok),
                decided!(optional_predicate(exterior), Ok),
            ) {
                let mut parameters: Vec<_> =
                    finite.into_iter().map(|(parameter, _)| parameter).collect();
                parameters.reserve(exterior.len());
                for (parameter, _) in exterior {
                    match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                        Classification::Decided(true) => {}
                        Classification::Decided(false) => parameters.push(parameter),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                let mut contacts = Vec::with_capacity(parameters.len());
                for parameter in parameters {
                    match self.parallel_contact_at_certified_parameter(other, parameter, policy)? {
                        Classification::Decided(Some(contact)) => contacts.push(contact),
                        Classification::Decided(None) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "algebraic-circle-parallel-kernel",
                    "exact-center-incident-ray",
                );
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                        contacts,
                        overlaps: Vec::new(),
                    },
                ));
            }
        }
        // General selected-normal frames benefit from rational substitution.
        // Other circle frames already own a compact direct analytic system;
        // rationalizing a nonlinear image can enlarge its coefficient field.
        // Dispatch depends on that evidence, never on an absent finite range.
        if incident.is_none()
            && self.uses_selected_parallel_normal_frame()
            && let Some(curve) = rational_component
            && let Some(intersections) = decided!(
                optional_specialization(
                    self.finite_parallel_intersections_from_rational_component(
                        &curve, range, policy
                    )?
                ),
                Ok
            )
        {
            return Ok(Classification::Decided(intersections));
        }
        let represented_rational_frame = if self
            .rational_circle_frame_is_compactly_representable(&policy.strict_counterpart())?
        {
            decided!(
                optional_predicate(self.represented_circle_frame(&policy.strict_counterpart())?),
                Ok
            )
            .is_some()
        } else {
            false
        };
        // Homogeneous equation builders and their cached parameter maps are
        // independent of the target domain. Prove the denominators needed by
        // this query on its actual finite cell, including retained endpoints.
        // The incident domain separately owns its rootless bridge and open
        // pole/speed barrier. A remote native singularity is not a premise.
        // The selected-normal builder shares this admission with fixed-distance
        // queries below; its target range is passed explicitly.
        if !self.uses_selected_parallel_normal_frame() {
            let source = other.source_power_basis()?;
            let needs_normal = represented_rational_frame
                || self.data.frame.rational().is_none()
                || real_sign(other.distance(), policy) != Some(RealSign::Zero);
            let speed = needs_normal
                .then(|| {
                    other
                        .differential()
                        .and_then(parallel_speed_squared_polynomial)
                })
                .transpose()?;
            for coefficients in source.weight.into_iter().chain(speed.as_deref()) {
                match polynomial_is_nonzero_on_parameter_range(coefficients, range, policy)? {
                    Classification::Decided(true) => {}
                    Classification::Decided(false) => {
                        return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        if self.uses_selected_chord_normal_frame() && !self.uses_retained_circle_parallel_system() {
            return self.represented_parallel_intersections(other, range, incident, policy);
        }
        if represented_rational_frame {
            let represented =
                self.represented_parallel_intersections(other, range, incident, policy)?;
            if incident.is_some()
                || !matches!(
                    &represented,
                    Classification::Decided(
                        BezierAlgebraicCuspSemicircleParallelIntersections2::CoincidentCircleComponent
                    )
                )
            {
                return Ok(represented);
            }
            // A finite coincident component still needs an authored parameter
            // map so booleans can split and retain its selected cells. The
            // represented system proves the topology cheaply; replay the
            // general analytic system below to construct that overlap evidence.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-circle-parallel-kernel",
                "represented-coincident-component-replay",
            );
        }
        if self.uses_selected_parallel_normal_frame() {
            return self
                .selected_parallel_normal_parallel_intersections(other, range, incident, policy);
        }
        // Missing geometric evidence leaves the pair in the solver.
        // Resource failures from either hull or their ordering stop it.
        if incident.is_none()
            && decided!(
                crate::Aabb2::prove_separation(
                    decided!(optional_predicate(self.conservative_bounds(policy)?), Ok),
                    decided!(
                        optional_predicate(
                            crate::curve_support::CurveSupport2::Parallel(other.clone())
                                .certified_outer_bounds(range, 0, policy)
                        ),
                        Ok
                    ),
                    policy,
                ),
                Ok
            )
        {
            return Ok(Classification::Decided(
                BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                    contacts: Vec::new(),
                    overlaps: Vec::new(),
                },
            ));
        }
        if self.uses_retained_circle_parallel_system() {
            let intersections = classification_after_work(
                self.recursive_circle_parallel_intersections(other, range, incident, policy)?,
            );
            if matches!(intersections, Classification::Uncertain(reason) if !reason.is_resource_failure())
                && self.uses_selected_chord_normal_frame()
            {
                return self.represented_parallel_intersections(other, range, incident, policy);
            }
            return Ok(intersections);
        }

        let system = self.parallel_system(other)?;
        let (shared_cusp_witness, witnessed_circular_component) = if incident.is_none() {
            if native_range && other.rational_source().is_some() {
                match decided!(
                    optional_specialization(
                        other.exact_circular_parallel_component(&CurveContext::STRICT)?
                    ),
                    Ok
                ) {
                    Some(curve) => (None, Some(curve)),
                    None => (self.parallel_source_cusp_witness(other)?, None),
                }
            } else {
                (self.parallel_source_cusp_witness(other)?, None)
            }
        } else {
            (None, None)
        };
        #[cfg(feature = "dispatch-trace")]
        if shared_cusp_witness.is_some() {
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "algebraic-circle-parallel-kernel",
                "shared-real-cusp-witness",
            );
        }
        // A shared witness fixes the first parameter. Preserve the second
        // axis in a single row, including for both parts of a radical.
        let reduce_bivariate = |polynomial: BivariatePolynomial| {
            if let Some(witness) = shared_cusp_witness.as_ref() {
                let row = decided!(
                    coefficient_storage(bivariate_specialize_first(&polynomial, witness)),
                    Ok
                );
                Ok(crate::storage::singleton(row).map(BivariatePolynomial::new))
            } else {
                reduce_algebraic_cusp_bivariate(polynomial, self.cusp_parameter(), policy)
            }
        };
        let reduce_expression =
            |expression: BezierAlgebraicCuspTwoTermExpression2| -> CurveResult<_> {
                let rational = decided!(reduce_bivariate(expression.rational)?, Ok);
                let radical = decided!(reduce_bivariate(expression.radical)?, Ok);
                Ok(Classification::Decided(
                    BezierAlgebraicCuspTwoTermExpression2 { rational, radical },
                ))
            };
        let incidence = decided!(reduce_bivariate(system.incidence)?, Ok);
        let circle = decided!(reduce_expression(system.circle)?, Ok);
        let selected_half_plane = decided!(reduce_expression(system.selected_half_plane)?, Ok);
        let speed_squared = decided!(reduce_bivariate(system.speed_squared)?, Ok);
        let tangent_cross_source = decided!(reduce_bivariate(system.tangent_cross_source)?, Ok);
        let diagonal_location = if same_source {
            let frame_parallel = frame_parallel.expect("same-source frame retained its parallel");
            let start_distance = frame_parallel.distance() + &self.data.radial_distance;
            let end_distance = frame_parallel.distance() - &self.data.radial_distance;
            if compare_reals(other.distance(), &start_distance, policy)
                == Some(std::cmp::Ordering::Equal)
            {
                Some(BezierAlgebraicCuspSemicircleContactLocation2::Start)
            } else if compare_reals(other.distance(), &end_distance, policy)
                == Some(std::cmp::Ordering::Equal)
            {
                Some(BezierAlgebraicCuspSemicircleContactLocation2::End)
            } else {
                None
            }
        } else {
            None
        };
        let projection_incidence = if diagonal_location.is_some() {
            let report = deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter(
                &incidence,
                CurveResultantParameter::First,
                &parameter_representation(self.cusp_parameter(), policy)?,
                policy.predicate_policy(),
            );
            if report.certainty == PredicateCertainty::Approximate {
                policy.observe_approximate_512();
            }
            match report.status {
                AlgebraicFiberDiagonalDeflationStatus::StorageUnavailable => {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::StorageUnavailable,
                    ));
                }
                AlgebraicFiberDiagonalDeflationStatus::BudgetExhausted => {
                    return Ok(Classification::Uncertain(
                        UncertaintyReason::BudgetExhausted,
                    ));
                }
                AlgebraicFiberDiagonalDeflationStatus::Deflated => {
                    report.reduced_polynomial.ok_or_else(|| {
                        CurveError::Topology(
                            "deflated cusp/parallel diagonal did not retain its residual".into(),
                        )
                    })?
                }
                AlgebraicFiberDiagonalDeflationStatus::NotARoot => {
                    return Err(CurveError::Topology(
                        "source-related cusp/parallel endpoint was not on the squared circle"
                            .into(),
                    ));
                }
                AlgebraicFiberDiagonalDeflationStatus::IdenticallyZeroFiber => {
                    // A positive-dimensional support fiber has no isolated
                    // diagonal factor to remove. Replay its authored radical
                    // branch below and let the overlap own the endpoint.
                    incidence.clone()
                }
                AlgebraicFiberDiagonalDeflationStatus::InvalidEvidence => {
                    return Err(CurveError::InvalidBezierAlgebraicParameter);
                }
                AlgebraicFiberDiagonalDeflationStatus::UnsupportedCoefficient => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                AlgebraicFiberDiagonalDeflationStatus::Undecided => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Predicate));
                }
            }
        } else {
            incidence.clone()
        };
        let residual_is_rootless = diagonal_location.is_some()
            && incident.is_none()
            && decided!(
                bivariate_fiber_has_strict_sign_certificate(
                    &projection_incidence,
                    self.cusp_parameter(),
                    range,
                    policy,
                )?,
                Ok
            );
        let projection = if residual_is_rootless {
            BezierAlgebraicFiberProjection2::Parameters(Vec::new())
        } else {
            let projected = if incident.is_some() {
                algebraic_selected_fiber_parameters_with_incident_ray(
                    &projection_incidence,
                    self.cusp_parameter(),
                    domain,
                    usize::MAX,
                    MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
                    policy,
                )?
            } else if let Some(witness) = shared_cusp_witness.as_ref() {
                selected_parameter_fiber_parameters(
                    &projection_incidence,
                    &BezierParameter2::Exact(witness.clone()),
                    MAX_PARALLEL_INTERSECTION_RESULTANT_DEGREE,
                    MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
                    range,
                    policy,
                )?
            } else {
                // The common system was reduced at the selected root above;
                // retain that quotient authority and reject conjugate roots
                // before the complete general-resultant fallback.
                algebraic_selected_reduced_fiber_parameters(
                    &projection_incidence,
                    self.cusp_parameter(),
                    range,
                    policy,
                )?
            };
            match projected {
                Classification::Decided(projection) => projection,
                Classification::Uncertain(UncertaintyReason::Unsupported) if incident.is_none() => {
                    // An exactly recognized rational circle is the one supported
                    // coefficient-field collapse: it preserves the source
                    // parameter and constructs no approximate geometry. Keep
                    // every other unsupported projection explicit.
                    let circular_component =
                        if let Some(curve) = witnessed_circular_component.as_ref() {
                            Classification::Decided(Some(curve.clone()))
                        } else if native_range {
                            other.exact_circular_parallel_component(&policy.strict_counterpart())?
                        } else {
                            Classification::Decided(None)
                        };
                    if let Some(curve) = decided!(optional_specialization(circular_component), Ok) {
                        match self.finite_parallel_intersections_from_rational_component(
                            &curve, range, policy,
                        )? {
                            Classification::Decided(Some(intersections)) => {
                                #[cfg(feature = "dispatch-trace")]
                                hyperreal::dispatch_trace::record(
                                    "hypercurve",
                                    "algebraic-circle-parallel-kernel",
                                    "exact-circular-component-fallback",
                                );
                                return Ok(Classification::Decided(intersections));
                            }
                            Classification::Decided(None) => {}
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        };
        let mut contact_incidence = incidence.clone();
        let candidates = match projection {
            BezierAlgebraicFiberProjection2::Parameters(parameters) => parameters,
            BezierAlgebraicFiberProjection2::IdenticallyZero => {
                if let Some(incident) = incident {
                    // The squared circle relation vanishes on the whole
                    // selected center fiber. One exact sample in the regular
                    // incident cell distinguishes a genuinely coincident
                    // supporting circle from the opposite radical sheet. A
                    // coincident component has infinitely many fillet
                    // centers, so retain that topology without allocating an
                    // artificial unbounded overlap chart. On the opposite
                    // sheet only common zeros of the two radical terms are
                    // geometric contacts; isolate all such finite and
                    // incident roots through the same quotient authority.
                    let sample = strict_sample_for_parallel_domain(range, Some(incident), policy)?;
                    let sample = match sample {
                        Classification::Decided(sample) => BezierParameter2::Exact(sample),
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                    let cusp_parameter = BezierParameter2::Algebraic(self.cusp_parameter().clone());
                    match algebraic_cusp_independent_radical_sum_sign(
                        &circle,
                        &speed_squared,
                        &cusp_parameter,
                        &sample,
                        policy,
                    )? {
                        Classification::Decided(RealSign::Zero) => {
                            return Ok(Classification::Decided(
                                BezierAlgebraicCuspSemicircleParallelIntersections2::CoincidentCircleComponent,
                            ));
                        }
                        Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                    let projected = algebraic_selected_fiber_parameters_with_incident_ray(
                        &circle.rational,
                        self.cusp_parameter(),
                        domain,
                        usize::MAX,
                        MAX_SELECTED_FIBER_QUOTIENT_DEGREE,
                        policy,
                    )?;
                    match projected {
                        Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(
                            parameters,
                        )) => {
                            contact_incidence = circle.rational.clone();
                            parameters
                        }
                        Classification::Decided(
                            BezierAlgebraicFiberProjection2::IdenticallyZero
                            | BezierAlgebraicFiberProjection2::Degenerate,
                        ) => {
                            return Ok(Classification::Decided(
                                BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                } else {
                    match self.replay_positive_dimensional_parallel_circle(
                        other,
                        range,
                        &circle,
                        &selected_half_plane,
                        system.diameter_side.clone(),
                        system.radius_squared_denominator.clone(),
                        &speed_squared,
                        policy,
                    )? {
                        Classification::Decided(
                            BezierAlgebraicCuspParallelComponentReplay2::Resolved(result),
                        ) => return Ok(Classification::Decided(result)),
                        Classification::Decided(
                            BezierAlgebraicCuspParallelComponentReplay2::IsolatedCandidates {
                                incidence,
                                parameters,
                            },
                        ) => {
                            contact_incidence = incidence;
                            parameters
                        }
                        Classification::Decided(
                            BezierAlgebraicCuspParallelComponentReplay2::Degenerate,
                        ) => {
                            return Ok(Classification::Decided(
                                BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
            }
            BezierAlgebraicFiberProjection2::Degenerate => {
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspSemicircleParallelIntersections2::DegenerateProjection,
                ));
            }
        };
        let cusp_parameter = BezierParameter2::Algebraic(self.cusp_parameter().clone());
        let mut diameter_side = Some(system.diameter_side);
        let finite_parameter_is_retained =
            |parameter: &BezierParameter2| -> CurveResult<Classification<bool>> {
                match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                    Classification::Decided(true) => Ok(Classification::Decided(true)),
                    Classification::Decided(false) => match incident {
                        Some(incident) => {
                            incident.contains_extension_parameter(&parameter.clone().into(), policy)
                        }
                        None => Ok(Classification::Decided(false)),
                    },
                    Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
                }
            };
        // A source-related start/end parallel meets this semicircle at the
        // retained cusp parameter by construction.  Its tangent is the same
        // source-tangent line as the semicircle endpoint tangent, so this is
        // an exact nontransverse contact.  Do not replay that deliberately
        // correlated diagonal root through the independent-root radical
        // predicate below: the latter is authoritative only for residual
        // projection roots.
        let mut contacts =
            Vec::with_capacity(candidates.len() + usize::from(diagonal_location.is_some()));
        if let Some(location) = diagonal_location {
            let retained = decided!(finite_parameter_is_retained(&cusp_parameter)?, Ok);
            if retained {
                contacts.push(BezierAlgebraicCuspSemicircleParallelContact2 {
                    parallel_parameter: cusp_parameter.clone(),
                    tangent_cross_sign: Some(RealSign::Zero),
                    location,
                    correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
                });
            }
        }
        for candidate in candidates {
            match finite_parameter_is_retained(&candidate)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
            let circle_sign = decided!(
                algebraic_cusp_correlated_radical_sum_sign(
                    &contact_incidence,
                    &circle,
                    &speed_squared,
                    &cusp_parameter,
                    &candidate,
                    policy,
                )?,
                Ok
            );
            if circle_sign != RealSign::Zero {
                continue;
            }
            let selected_sign = decided!(
                algebraic_cusp_correlated_radical_sum_sign(
                    &contact_incidence,
                    &selected_half_plane,
                    &speed_squared,
                    &cusp_parameter,
                    &candidate,
                    policy,
                )?,
                Ok
            );
            if selected_sign == RealSign::Negative {
                continue;
            }
            let location = if selected_sign == RealSign::Zero {
                let expression = diameter_side
                    .take()
                    .expect("diameter-side expression is reduced at most once");
                let reduced = decided!(reduce_expression(expression)?, Ok);
                diameter_side = Some(reduced);
                match algebraic_cusp_correlated_radical_sum_sign(
                    &contact_incidence,
                    diameter_side
                        .as_ref()
                        .expect("reduced diameter-side expression was retained"),
                    &speed_squared,
                    &cusp_parameter,
                    &candidate,
                    policy,
                )? {
                    Classification::Decided(RealSign::Positive) => {
                        BezierAlgebraicCuspSemicircleContactLocation2::Start
                    }
                    Classification::Decided(RealSign::Negative) => {
                        BezierAlgebraicCuspSemicircleContactLocation2::End
                    }
                    Classification::Decided(RealSign::Zero) => {
                        return Err(CurveError::Topology(
                            "nonzero algebraic semicircle radius had an indeterminate diameter endpoint"
                                .into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            } else {
                BezierAlgebraicCuspSemicircleContactLocation2::Interior
            };
            let source_cross = decided!(
                algebraic_selected_correlated_predicate_sign(
                    &contact_incidence,
                    &tangent_cross_source,
                    &cusp_parameter,
                    &candidate,
                    policy,
                )?,
                Ok
            );
            let tangent_cross_sign = decided!(
                other.apply_parallel_derivative_scale_to_tangent_sign(
                    Classification::Decided(source_cross),
                    &candidate,
                    None,
                    policy,
                )?,
                Ok
            );
            contacts.push(BezierAlgebraicCuspSemicircleParallelContact2 {
                parallel_parameter: candidate,
                tangent_cross_sign,
                location,
                correlation: BezierAlgebraicCuspSemicircleParallelCorrelation2::Map,
            });
        }
        Ok(Classification::Decided(
            BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped {
                contacts,
                overlaps: Vec::new(),
            },
        ))
    }

    /// Replays an identically-zero squared circle fiber on the authored
    /// radical branch and, when selected, clips it to the retained semicircle.
    ///
    /// Regularity gives `S > 0` on the complete parallel range. From
    /// `A^2 S - B^2 == 0`, one exact interior sign therefore distinguishes the
    /// selected circle branch from its opposite on every nonzero cell. Common
    /// zeros remain isolated candidates on the opposite branch. On the
    /// selected branch, roots of the squared half-plane expression partition
    /// the parameter range; exact unsquared replay retains only its positive
    /// cells as overlap evidence.
    #[allow(clippy::too_many_arguments)]
    pub(in crate::bezier_offset) fn replay_positive_dimensional_parallel_circle(
        &self,
        other: &BezierParallel2,
        range: &CurveParameterRange2,
        circle: &BezierAlgebraicCuspTwoTermExpression2,
        selected_half_plane: &BezierAlgebraicCuspTwoTermExpression2,
        diameter_side: BezierAlgebraicCuspTwoTermExpression2,
        radius_squared_denominator: BivariatePolynomial,
        speed_squared: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspParallelComponentReplay2>> {
        let retained_range = range;
        let [retained_start, retained_end] = decided!(range.ordered_endpoints(policy)?, Ok);
        // Only the one-field sign replay needs ordinary algebraic parameters.
        // Publish the original boundaries, so clipping retains their identity.
        let promote = |parameter: &CurveParameter2| {
            policy.strict_predicate_pass(|| parameter.promoted_bezier_parameter_complete(policy))
        };
        let start = decided!(promote(retained_start)?, Ok);
        let end = decided!(promote(retained_end)?, Ok);
        let range = &BezierParameterRange2::new_validated(start, end);
        let cusp_parameter = BezierParameter2::Algebraic(self.cusp_parameter().clone());
        let mut circle_zeros = Vec::new();
        let circle_is_rootless = decided!(
            bivariate_fiber_has_strict_sign_certificate(
                &circle.rational,
                self.cusp_parameter(),
                retained_range,
                policy,
            )?,
            Ok
        );
        if !circle_is_rootless {
            let projection = decided!(
                selected_fiber_parameters(
                    &circle.rational,
                    &cusp_parameter,
                    retained_range,
                    policy,
                )?,
                Ok
            );
            let parameters = match projection {
                BezierAlgebraicFiberProjection2::Parameters(parameters) => parameters,
                // The squared relation A² S − B² vanishes on this fiber.
                // If A vanishes identically, so does B. There is no isolated
                // sheet switch. Continue with the regular interior sample
                // and clip the overlap against the selected half-plane.
                BezierAlgebraicFiberProjection2::IdenticallyZero => Vec::new(),
                BezierAlgebraicFiberProjection2::Degenerate => {
                    return Ok(Classification::Decided(
                        BezierAlgebraicCuspParallelComponentReplay2::Degenerate,
                    ));
                }
            };
            for parameter in parameters {
                let after_start =
                    match parameter.cmp_by_refinement_with_policy(range.start(), policy)? {
                        Classification::Decided(std::cmp::Ordering::Less) => false,
                        Classification::Decided(
                            std::cmp::Ordering::Equal | std::cmp::Ordering::Greater,
                        ) => true,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                let before_end =
                    match parameter.cmp_by_refinement_with_policy(range.end(), policy)? {
                        Classification::Decided(std::cmp::Ordering::Greater) => false,
                        Classification::Decided(
                            std::cmp::Ordering::Equal | std::cmp::Ordering::Less,
                        ) => true,
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                if after_start && before_end {
                    circle_zeros.push(parameter);
                }
            }
        }

        // Do not sample a common zero of the two radical branches. The
        // projected rational-term roots partition the range into cells on
        // which the selected-versus-opposite branch is constant.
        let sample = if circle_is_rootless {
            match range
                .start()
                .strict_scalar_between_ordered(range.end(), policy)?
            {
                Classification::Decided(sample) => Some(BezierParameter2::Exact(sample)),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        } else {
            let mut left = range.start();
            let mut sample = None;
            for zero in &circle_zeros {
                match left.cmp_by_refinement_with_policy(zero, policy)? {
                    Classification::Decided(std::cmp::Ordering::Less) => {
                        sample = Some(match left.strict_scalar_between_ordered(zero, policy)? {
                            Classification::Decided(sample) => BezierParameter2::Exact(sample),
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        });
                        break;
                    }
                    Classification::Decided(std::cmp::Ordering::Equal) => left = zero,
                    Classification::Decided(std::cmp::Ordering::Greater) => {
                        return Err(CurveError::Topology(
                            "algebraic cusp circle roots were not ordered".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if sample.is_none() {
                sample = match left.cmp_by_refinement_with_policy(range.end(), policy)? {
                    Classification::Decided(std::cmp::Ordering::Less) => Some(
                        match left.strict_scalar_between_ordered(range.end(), policy)? {
                            Classification::Decided(sample) => BezierParameter2::Exact(sample),
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        },
                    ),
                    Classification::Decided(std::cmp::Ordering::Equal) => None,
                    Classification::Decided(std::cmp::Ordering::Greater) => {
                        return Err(CurveError::Topology(
                            "algebraic cusp circle roots exceeded their range".into(),
                        ));
                    }
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                };
            }
            sample
        };
        let Some(sample) = sample else {
            return Ok(Classification::Decided(
                BezierAlgebraicCuspParallelComponentReplay2::Degenerate,
            ));
        };
        let branch_sign = decided!(
            algebraic_cusp_independent_radical_sum_sign(
                circle,
                speed_squared,
                &cusp_parameter,
                &sample,
                policy,
            )?,
            Ok
        );
        if branch_sign != RealSign::Zero {
            return Ok(Classification::Decided(
                BezierAlgebraicCuspParallelComponentReplay2::IsolatedCandidates {
                    incidence: circle.rational.clone(),
                    parameters: circle_zeros,
                },
            ));
        }

        let half_incidence = bivariate_subtract(
            &bivariate_multiply(
                &bivariate_multiply(&selected_half_plane.rational, &selected_half_plane.rational),
                speed_squared,
            ),
            &bivariate_multiply(&selected_half_plane.radical, &selected_half_plane.radical),
        );
        let half_incidence = decided!(
            reduce_algebraic_cusp_bivariate(half_incidence, self.cusp_parameter(), policy)?,
            Ok
        );
        let projected = match selected_fiber_parameters(
            &half_incidence,
            &cusp_parameter,
            retained_range,
            policy,
        )? {
            Classification::Decided(BezierAlgebraicFiberProjection2::Parameters(parameters)) => {
                parameters
            }
            Classification::Decided(
                BezierAlgebraicFiberProjection2::IdenticallyZero
                | BezierAlgebraicFiberProjection2::Degenerate,
            ) => {
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspParallelComponentReplay2::Degenerate,
                ));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };

        /// Pair a cut used in radical predicates with the parameter to
        /// publish on an overlap of the parallel and selected semicircle.
        #[derive(Clone)]
        struct Boundary {
            /// Promoted trim or projected half-plane root used for exact signs.
            parameter: BezierParameter2,
            /// Keep the original trim at either end, even when a projected
            /// root coincides with it. Interior cuts use the root itself.
            retained_parameter: CurveParameter2,
            /// True for a projected cut verified on the unsquared half-plane.
            /// Use its incidence relation for signs and mapped contacts.
            selected_relation: bool,
        }

        let mut start = Boundary {
            parameter: range.start().clone(),
            retained_parameter: retained_start.clone(),
            selected_relation: false,
        };
        let mut end = Boundary {
            parameter: range.end().clone(),
            retained_parameter: retained_end.clone(),
            selected_relation: false,
        };
        let mut interior = Vec::new();
        for parameter in projected {
            let selected_sign = decided!(
                algebraic_cusp_correlated_radical_sum_sign(
                    &half_incidence,
                    selected_half_plane,
                    speed_squared,
                    &cusp_parameter,
                    &parameter,
                    policy,
                )?,
                Ok
            );
            if selected_sign != RealSign::Zero {
                continue;
            }
            let start_order = decided!(
                parameter.cmp_by_refinement_with_policy(range.start(), policy)?,
                Ok
            );
            let end_order = decided!(
                parameter.cmp_by_refinement_with_policy(range.end(), policy)?,
                Ok
            );
            match (start_order, end_order) {
                (std::cmp::Ordering::Equal, _) => {
                    start.parameter = parameter.clone();
                    start.selected_relation = true;
                }
                (_, std::cmp::Ordering::Equal) => {
                    end.parameter = parameter.clone();
                    end.selected_relation = true;
                }
                (std::cmp::Ordering::Greater, std::cmp::Ordering::Less) => {
                    let boundary = Boundary {
                        retained_parameter: parameter.clone().into(),
                        parameter,
                        selected_relation: true,
                    };
                    interior.push(boundary);
                }
                _ => {}
            }
        }
        let mut boundaries = Vec::with_capacity(interior.len() + 2);
        boundaries.push(start);
        boundaries.extend(interior);
        boundaries.push(end);

        let diameter_side = decided!(
            reduce_algebraic_cusp_radical_expression(diameter_side, self.cusp_parameter(), policy,)?,
            Ok
        );
        let radius_squared_denominator = decided!(
            reduce_algebraic_cusp_bivariate(
                radius_squared_denominator,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        let parameter_map = self.parallel_parameter_map_from_reduced(
            other,
            half_incidence.clone(),
            diameter_side.clone(),
            radius_squared_denominator,
            speed_squared.clone(),
            policy,
        )?;
        let endpoint = |boundary: &Boundary| {
            let selected_sign = if boundary.selected_relation {
                algebraic_cusp_correlated_radical_sum_sign(
                    &half_incidence,
                    selected_half_plane,
                    speed_squared,
                    &cusp_parameter,
                    &boundary.parameter,
                    policy,
                )
            } else {
                algebraic_cusp_independent_radical_sum_sign(
                    selected_half_plane,
                    speed_squared,
                    &cusp_parameter,
                    &boundary.parameter,
                    policy,
                )
            }?;
            let location = match selected_sign {
                Classification::Decided(RealSign::Positive) => {
                    BezierAlgebraicCuspSemicircleContactLocation2::Interior
                }
                Classification::Decided(RealSign::Zero) => {
                    let diameter_sign = if boundary.selected_relation {
                        algebraic_cusp_correlated_radical_sum_sign(
                            &half_incidence,
                            &diameter_side,
                            speed_squared,
                            &cusp_parameter,
                            &boundary.parameter,
                            policy,
                        )
                    } else {
                        algebraic_cusp_independent_radical_sum_sign(
                            &diameter_side,
                            speed_squared,
                            &cusp_parameter,
                            &boundary.parameter,
                            policy,
                        )
                    }?;
                    match diameter_sign {
                        Classification::Decided(RealSign::Positive) => {
                            BezierAlgebraicCuspSemicircleContactLocation2::Start
                        }
                        Classification::Decided(RealSign::Negative) => {
                            BezierAlgebraicCuspSemicircleContactLocation2::End
                        }
                        Classification::Decided(RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "positive-radius cusp overlap endpoint had zero diameter side"
                                    .into(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    }
                }
                Classification::Decided(RealSign::Negative) => {
                    return Err(CurveError::Topology(
                        "selected cusp overlap cell acquired a negative endpoint".into(),
                    ));
                }
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let contact = BezierAlgebraicCuspSemicircleParallelContact2 {
                parallel_parameter: boundary.parameter.clone(),
                tangent_cross_sign: Some(RealSign::Zero),
                location,
                correlation: if boundary.selected_relation {
                    BezierAlgebraicCuspSemicircleParallelCorrelation2::Map
                } else {
                    BezierAlgebraicCuspSemicircleParallelCorrelation2::Independent
                },
            };
            Ok(Classification::Decided((
                parameter_map.contact_parameter(&contact),
                contact,
            )))
        };

        let mut overlaps = Vec::new();
        let mut covered_boundaries = vec![false; boundaries.len()];
        for (index, pair) in boundaries.windows(2).enumerate() {
            let cell_sample = match pair[0]
                .parameter
                .strict_scalar_between_ordered(&pair[1].parameter, policy)?
            {
                Classification::Decided(sample) => BezierParameter2::Exact(sample),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            };
            let sign = decided!(
                algebraic_cusp_independent_radical_sum_sign(
                    selected_half_plane,
                    speed_squared,
                    &cusp_parameter,
                    &cell_sample,
                    policy,
                )?,
                Ok
            );
            if sign == RealSign::Negative {
                continue;
            }
            if sign == RealSign::Zero {
                return Ok(Classification::Decided(
                    BezierAlgebraicCuspParallelComponentReplay2::Degenerate,
                ));
            }
            let (first_cusp, _) = decided!(endpoint(&pair[0])?, Ok);
            let (second_cusp, _) = decided!(endpoint(&pair[1])?, Ok);
            let order = decided!(first_cusp.cmp_by_refinement(&second_cusp, policy)?, Ok);
            let (cusp_start, cusp_end, orientation) = match order {
                std::cmp::Ordering::Less => {
                    (first_cusp, second_cusp, CurveOverlapOrientation2::Same)
                }
                std::cmp::Ordering::Greater => {
                    (second_cusp, first_cusp, CurveOverlapOrientation2::Reversed)
                }
                std::cmp::Ordering::Equal => {
                    return Err(CurveError::Topology(
                        "positive parallel overlap mapped to a zero cusp range".into(),
                    ));
                }
            };
            covered_boundaries[index] = true;
            covered_boundaries[index + 1] = true;
            overlaps.push(BezierAlgebraicCuspSemicircleMappedOverlap2 {
                other_range: CurveParameterRange2::new_validated(
                    pair[0].retained_parameter.clone(),
                    pair[1].retained_parameter.clone(),
                ),
                cusp_start,
                cusp_end,
                orientation,
                parameter_map: BezierAlgebraicCuspSemicircleMappedOverlapMap2::Parallel(
                    parameter_map.clone(),
                ),
                map_reversed: false,
            });
        }
        let mut contacts = Vec::new();
        for (index, boundary) in boundaries.iter().enumerate() {
            if covered_boundaries[index] || !boundary.selected_relation {
                continue;
            }
            let (_, contact) = decided!(endpoint(boundary)?, Ok);
            if !contacts
                .iter()
                .any(|existing: &BezierAlgebraicCuspSemicircleParallelContact2| {
                    matches!(
                        existing
                            .parallel_parameter
                            .same_value(&contact.parallel_parameter, policy),
                        Ok(Classification::Decided(true))
                    )
                })
            {
                contacts.push(contact);
            }
        }
        Ok(Classification::Decided(
            BezierAlgebraicCuspParallelComponentReplay2::Resolved(
                BezierAlgebraicCuspSemicircleParallelIntersections2::Mapped { contacts, overlaps },
            ),
        ))
    }

    /// Builds one pair-shared exact contact-to-semicircle parameter map for an
    /// analytic parallel without introducing another algebraic-number tower.
    pub(crate) fn parallel_parameter_map(
        &self,
        other: &BezierParallel2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierAlgebraicCuspSemicircleParallelParameterMap2>> {
        decided!(crate::policy::decided_after_work(()), Ok);
        decided!(self.consume_frame_policy(policy)?, Ok);
        if self.uses_retained_circle_parallel_system() {
            match self.recursive_circle_parallel_system(other, policy)? {
                Classification::Decided(system) => {
                    return self
                        .parallel_contact_map(
                            other,
                            BezierAlgebraicCuspSemicircleParallelParameterMapSystem2::Recursive {
                                system,
                            },
                            policy,
                        )
                        .map(Classification::Decided);
                }
                Classification::Uncertain(reason)
                    if reason.is_resource_failure() || !self.uses_selected_chord_normal_frame() =>
                {
                    return Ok(Classification::Uncertain(reason));
                }
                Classification::Uncertain(_) => {}
            }
        }
        if self.uses_selected_chord_normal_frame() {
            let system = decided!(self.represented_parallel_system(other, policy)?, Ok);
            return self
                .parallel_contact_map(
                    other,
                    BezierAlgebraicCuspSemicircleParallelParameterMapSystem2::Represented {
                        system,
                    },
                    policy,
                )
                .map(Classification::Decided);
        }
        let system = self.parallel_system(other)?;
        let incidence = decided!(
            reduce_algebraic_cusp_bivariate(system.incidence, self.cusp_parameter(), policy)?,
            Ok
        );
        let diameter_rational = decided!(
            reduce_algebraic_cusp_bivariate(
                system.diameter_side.rational,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        let diameter_radical = decided!(
            reduce_algebraic_cusp_bivariate(
                system.diameter_side.radical,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        let radius_squared_denominator = decided!(
            reduce_algebraic_cusp_bivariate(
                system.radius_squared_denominator,
                self.cusp_parameter(),
                policy,
            )?,
            Ok
        );
        let speed_squared = decided!(
            reduce_algebraic_cusp_bivariate(system.speed_squared, self.cusp_parameter(), policy,)?,
            Ok
        );
        self.parallel_parameter_map_from_reduced(
            other,
            incidence,
            BezierAlgebraicCuspTwoTermExpression2 {
                rational: diameter_rational,
                radical: diameter_radical,
            },
            radius_squared_denominator,
            speed_squared,
            policy,
        )
        .map(Classification::Decided)
    }

    /// Share the reduced incidence and diameter equations, speed and
    /// radius denominator in a one-field correspondence. Retain the
    /// construction policy and begin with an empty parameter cache.
    pub(in crate::bezier_offset) fn parallel_parameter_map_from_reduced(
        &self,
        other: &BezierParallel2,
        incidence: BivariatePolynomial,
        diameter_side: BezierAlgebraicCuspTwoTermExpression2,
        radius_squared_denominator: BivariatePolynomial,
        speed_squared: BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<BezierAlgebraicCuspSemicircleParallelParameterMap2> {
        self.parallel_contact_map(
            other,
            BezierAlgebraicCuspSemicircleParallelParameterMapSystem2::OneField {
                cusp_parameter: BezierParameter2::Algebraic(self.cusp_parameter().clone()),
                incidence,
                diameter: diameter_side,
                radius_squared_denominator,
                speed_squared,
            },
            policy,
        )
    }

    /// Publish the selected normal sheet and its equations with a fresh
    /// parameter cache. All frame systems share the same allocation and
    /// work checks. Failure leaves no map for subsequent angular replay.
    fn parallel_contact_map(
        &self,
        other: &BezierParallel2,
        system: BezierAlgebraicCuspSemicircleParallelParameterMapSystem2,
        policy: &CurveContext,
    ) -> CurveResult<BezierAlgebraicCuspSemicircleParallelParameterMap2> {
        crate::policy::curve_result_with_work(|| {
            Ok(BezierAlgebraicCuspSemicircleParallelParameterMap2 {
                data: crate::storage::share(
                    BezierAlgebraicCuspSemicircleParallelParameterMapData2 {
                        semicircle: self.clone(),
                        parallel: other.clone(),
                        system,
                        policy: policy.retained_object_policy(),
                        parameter_cache: BezierAlgebraicCuspSemicircleParameterCache2::default(),
                    },
                )?,
            })
        })
    }
}

/// Candidates of a selected-normal circle/parallel incidence from its
/// diagonal-deflated residual.
///
/// The authored diagonal root `candidate == center` is often a tangential,
/// repeated contact, which makes isolating the full incidence costly. When
/// the residual is certified nonzero on the diagonal at the center, the
/// incidence's roots in `range` are exactly the residual's roots there plus
/// the simple diagonal root, which is retained over the linear diagonal
/// factor itself. Returns `None` when that certificate is unavailable, so
/// the caller isolates the full incidence. Storage refusal or exhaustion
/// stops the query before fallback or publication of the residual roots.
fn selected_normal_deflated_diagonal_candidates(
    residual: &BivariatePolynomial,
    center: &BezierAlgebraicParameter2,
    range: &CurveParameterRange2,
    policy: &CurveContext,
) -> CurveResult<Classification<Option<Vec<BezierAlgebraicSelectedFiberParameter2>>>> {
    decided!(crate::policy::poll_work(), Ok);
    let on_diagonal = decided!(
        coefficient_storage(bivariate_substitute_second_equal_first(residual)),
        Ok
    );
    let center_parameter = BezierParameter2::Algebraic(center.clone());
    let sign = signed_coefficients_at_parameter(&on_diagonal, &center_parameter, policy)?;
    match decided!(optional_predicate(sign), Ok) {
        Some(RealSign::Positive | RealSign::Negative) => {}
        Some(RealSign::Zero) | None => return Ok(Classification::Decided(None)),
    }
    let mut candidates = match selected_fiber_parameters_in_range(residual, center, range, policy)?
    {
        Classification::Decided(Some(candidates)) => candidates,
        Classification::Decided(None) => return Ok(Classification::Decided(None)),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    };
    match CurveParameterDomain2::new(range, None)
        .contains_finite_parameter(&center_parameter.into(), policy)?
    {
        Classification::Decided(true) => {}
        Classification::Decided(false) => return Ok(Classification::Decided(Some(candidates))),
        Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
    }
    let diagonal = decided!(
        crate::storage::affine_grid(&Real::one(), &(-Real::one()), &Real::zero()),
        Ok
    );
    let authority = BezierAlgebraicSelectedFiberAuthority2::new(diagonal, center.clone(), policy)?;
    let diagonal_root = authority.parameter(IsolatedRootInterval {
        lower: center.interval().start().clone(),
        upper: center.interval().end().clone(),
        exact_root: None,
        distinct_root_count: 1,
    })?;
    // Keep the isolator's ascending order. The residual is nonzero at the
    // center, so each comparison separates distinct values.
    let diagonal_curve_parameter = CurveParameter2::from_selected_fiber(diagonal_root.clone());
    let mut index = 0;
    while let Some(candidate) = candidates.get(index) {
        match CurveParameter2::from_selected_fiber(candidate.clone())
            .cmp_by_refinement(&diagonal_curve_parameter, policy)?
        {
            Classification::Decided(std::cmp::Ordering::Less) => index += 1,
            Classification::Decided(std::cmp::Ordering::Greater) => break,
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return Err(CurveError::Topology(
                    "a residual root equaled the certified nonzero diagonal root".into(),
                ));
            }
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
    }
    decided!(
        crate::storage::insert(&mut candidates, index, diagonal_root),
        Ok
    );
    Ok(crate::policy::decided_after_work(Some(candidates)))
}

/// The residual 4u−1 has one unit root below the positive root of
/// 2t²−1. Only a proved nonzero residual at t permits insertion of t.
/// Refusing the proof or list growth cannot authorize another solver.
#[test]
fn selected_normal_diagonal_resources() {
    use crate::test_support::{after_denial, decided_ok, sqrt_half_parameter};
    let center = sqrt_half_parameter();
    let residual = BivariatePolynomial::new(vec![vec![Real::from(-1), Real::from(4)]]);
    let range = CurveParameterRange2::unit();
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let run =
            || selected_normal_deflated_diagonal_candidates(&residual, &center, &range, &policy);
        after_denial(|| {
            assert_eq!(
                run().unwrap(),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            crate::bezier_offset::refuse_matching_row::<Real, _>(2, 0, run).unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let blocked = crate::storage::interrupt_growth::<BezierAlgebraicSelectedFiberParameter2, _>(
            0, None, run,
        );
        assert_eq!(
            blocked.unwrap(),
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        );
        let roots = decided_ok(run()).unwrap();
        assert_eq!(roots.len(), 2);
        let quarter = (Real::one() / Real::from(4)).unwrap();
        assert_eq!(
            decided_ok(roots[0].order_to_real(&quarter, &policy)),
            std::cmp::Ordering::Equal
        );
        assert_eq!(
            decided_ok(
                roots[1]
                    .cmp_bezier_parameter(&BezierParameter2::Algebraic(center.clone()), &policy,)
            ),
            std::cmp::Ordering::Equal
        );
        assert_eq!(
            decided_ok(roots[0].cmp_by_refinement(&roots[1], &policy)),
            std::cmp::Ordering::Less
        );
    }
}
