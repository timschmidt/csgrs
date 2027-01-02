//! Circle contacts of Bézier sources and their signed normal parallels.
//!
//! The source chart is (X,Y)/W. For a center C put D = (X,Y) − WC.
//! The source equation is D·D − R²W² = 0 wherever W is nonzero.
//! For a signed left displacement d and oriented tangent H, define
//! A = D·D + (d² − R²)W² and B = 2dW (H × D). The selected sheet
//! satisfies A |H| + B = 0. Squaring loses that sign constraint.
//! Check each candidate of the squared equation against the domain,
//! nonzero weight, regular frame and original signs. An identically
//! zero equation needs a separate overlap decision.
//!
//! Reservations cover coefficient and contact slots. Scalar arithmetic
//! and the root solver have their own resource requirements.

use super::*;
use crate::bezier_algebraic_image::quotient::product;
use crate::bezier_power::{
    polynomial_difference, polynomial_scaled, polynomial_sum, scaled_copy, squared_norm,
};
use crate::policy::{check_curve_work, classify_resource_errors, poll_work};

#[cfg(test)]
mod tests;

/// Subtract the weighted center in homogeneous coordinates. Keep the
/// source degree and all explicit zeros, even for an affine chart.
fn centered_coordinates(
    source: &BezierParallelPowerBasisRef<'_>,
    weight: &[Real],
    center: &Point2,
) -> CurveResult<[Vec<Real>; 2]> {
    Ok([
        polynomial_difference(source.x_numerator, &scaled_copy(weight, center.x())?)?,
        polynomial_difference(source.y_numerator, &scaled_copy(weight, center.y())?)?,
    ])
}

/// Two signed terms of the unsquared equation, in ascending source
/// powers. Keep both until the last isolated candidate has been tested.
struct CircleEquation {
    /// A, the part independent of the choice of unit normal.
    radial: Vec<Real>,
    /// B, the signed projection term after multiplication by |H|.
    normal: Vec<Real>,
}

impl CircleEquation {
    /// Use the oriented field selected by the caller. Negating the
    /// homogeneous chart reverses both D and W, preserving B. A refused
    /// row discards the entire equation.
    fn new(
        source: &BezierParallelPowerBasisRef<'_>,
        differential: &BezierParallelDifferential2,
        center: &Point2,
        radius_squared: &Real,
        distance: &Real,
    ) -> CurveResult<Self> {
        let unit = [Real::one()];
        let weight = source.weight.unwrap_or(&unit);
        let [x, y] = centered_coordinates(source, weight, center)?;
        check_curve_work()?;
        let delta = distance * distance - radius_squared;
        let radial = polynomial_sum(
            &squared_norm(&x, &y)?,
            &polynomial_scaled(require_slots(product(weight, weight))?, &delta),
        )?;
        check_curve_work()?;
        let projection = polynomial_difference(
            &require_slots(product(&y, &differential.tangent_x))?,
            &require_slots(product(&x, &differential.tangent_y))?,
        )?;
        let normal = polynomial_scaled(
            require_slots(product(weight, &projection))?,
            &(Real::from(2_u8) * distance),
        );
        Ok(Self { radial, normal })
    }

    /// Form A² |H|² − B² for both normal directions. No degree
    /// reduction here may change the rows used for certified deflation.
    fn squared_relation(&self, speed_squared: &[Real]) -> CurveResult<Vec<Real>> {
        let square = require_slots(product(&self.radial, &self.radial))?;
        check_curve_work()?;
        let scaled = require_slots(product(&square, speed_squared))?;
        drop(square);
        check_curve_work()?;
        polynomial_difference(
            &scaled,
            &require_slots(product(&self.normal, &self.normal))?,
        )
    }

    /// Return the sign of A on the selected sheet. Equal nonzero signs
    /// identify the opposite sheet. If exactly one term vanishes, the
    /// candidate contradicts the squared equation on this regular cell.
    fn selected_radial_sign(
        &self,
        candidate: &BezierParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<RealSign>>> {
        let radial = decided!(
            signed_coefficients_at_parameter(&self.radial, candidate, policy)?,
            Ok
        );
        let normal = decided!(
            signed_coefficients_at_parameter(&self.normal, candidate, policy)?,
            Ok
        );
        match (radial, normal) {
            (RealSign::Zero, RealSign::Zero)
            | (RealSign::Positive, RealSign::Negative)
            | (RealSign::Negative, RealSign::Positive) => Ok(decided_after_work(Some(radial))),
            (RealSign::Positive, RealSign::Positive) | (RealSign::Negative, RealSign::Negative) => {
                Ok(decided_after_work(None))
            }
            _ => Err(CurveError::Topology(
                "squared parallel-circle candidate lost its exact mate".into(),
            )),
        }
    }
}

/// Keep isolated source contacts on the affine component of the open
/// ray incident to the anchor. Candidates arrive in order away from
/// the anchor. Exclude the first pole and every later root. Verify the
/// original weight at each survivor. Refusal discards the complete list.
fn source_ray_contacts(
    candidates: Vec<BezierParameter2>,
    weight: Option<&[Real]>,
    anchor: &Real,
    direction: BezierParameterRayDirection2,
    policy: &CurveContext,
) -> CurveResult<Classification<Vec<BezierParameter2>>> {
    let Some(weight) = weight else {
        return Ok(decided_after_work(candidates));
    };
    let weight = match polynomial_from_coefficients(decided!(storage::copy(weight), Ok), policy)? {
        Classification::Decided(Some(weight)) => weight,
        Classification::Decided(None) => {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        Classification::Uncertain(reason) => {
            return Ok(Classification::Uncertain(reason));
        }
    };
    let barrier = decided!(
        weight.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
        Ok
    )
    .into_iter()
    .next();

    let mut retained = decided!(storage::workspace(candidates.len()), Ok);
    for candidate in candidates {
        if let Some(barrier) = barrier.as_ref() {
            let ordering = decided!(
                candidate.cmp_by_refinement_with_policy(barrier, policy)?,
                Ok
            );
            let before_barrier = match direction {
                BezierParameterRayDirection2::Decreasing => ordering == std::cmp::Ordering::Greater,
                BezierParameterRayDirection2::Increasing => ordering == std::cmp::Ordering::Less,
            };
            if !before_barrier {
                continue;
            }
        }
        match signed_coefficients_at_parameter(weight.coefficients(), &candidate, policy)? {
            Classification::Decided(RealSign::Positive | RealSign::Negative) => {}
            Classification::Decided(RealSign::Zero) => continue,
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        }
        retained.push(candidate);
    }
    Ok(decided_after_work(retained))
}

impl BezierParallel2 {
    /// Form the source equation without computing a tangent or requiring
    /// regularity. The caller excludes poles. An identically zero equation
    /// has no isolated root list and returns boundary uncertainty.
    fn source_circle_polynomial(
        &self,
        center: &Point2,
        radius_squared: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<BezierParameterPolynomial>> {
        decided!(poll_work(), Ok);
        let source = self.source_power_basis()?;
        let unit = [Real::one()];
        let weight = source.weight.unwrap_or(&unit);
        let equation = || {
            let [x, y] = centered_coordinates(&source, weight, center)?;
            check_curve_work()?;
            polynomial_difference(
                &squared_norm(&x, &y)?,
                &polynomial_scaled(require_slots(product(weight, weight))?, radius_squared),
            )
        };
        let incidence = decided!(
            classify_resource_errors(equation().map(decided_after_work))?,
            Ok
        );
        match polynomial_from_coefficients(incidence, policy)? {
            Classification::Decided(Some(polynomial)) => Ok(Classification::Decided(polynomial)),
            Classification::Decided(None) => {
                Ok(Classification::Uncertain(UncertaintyReason::Boundary))
            }
            Classification::Uncertain(reason) => Ok(Classification::Uncertain(reason)),
        }
    }

    /// Isolate source contacts in the supplied range, including stationary
    /// parameters. A weight zero anywhere in the range blocks this solve.
    /// Recheck the work scope even for a cached source chart.
    pub(crate) fn source_circle_incidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        Ok(self
            .finite_source_circle_roots(center, radius_squared, range, policy)?
            .map(|(_, roots)| roots))
    }

    /// Retain the original equation with the isolated parameters so a
    /// zero-distance crossing can differentiate it even at a stationary
    /// root. A square-free isolation polynomial loses that multiplicity.
    fn finite_source_circle_roots(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<(BezierParameterPolynomial, Vec<BezierParameter2>)>> {
        decided!(poll_work(), Ok);
        let source = self.source_power_basis()?;
        if let Some(weight) = source.weight {
            match polynomial_is_nonzero_on_parameter_range(weight, range, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let incidence = decided!(
            self.source_circle_polynomial(center, radius_squared, policy)?,
            Ok
        );
        let roots = decided!(
            CurveParameterDomain2::new(range, None).finite_roots(&incidence, policy)?,
            Ok
        );
        Ok(decided_after_work((incidence, roots)))
    }

    /// Solves source-curve circle incidence on the finite component of one
    /// incident exterior parameter ray.
    ///
    /// The first rational weight zero is a projective pole barrier: roots at
    /// or beyond it do not belong to the endpoint's connected affine support.
    /// Polynomial sources have no barrier. This is the shared exterior-domain
    /// authority used by exact chamfer setback construction. A refused
    /// weight copy or result list blocks the complete query.
    pub(crate) fn source_circle_incidence_on_incident_ray(
        &self,
        center: &Point2,
        radius_squared: &Real,
        anchor: &Real,
        direction: BezierParameterRayDirection2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParameter2>>> {
        let incidence = decided!(
            self.source_circle_polynomial(center, radius_squared, policy)?,
            Ok
        );
        let candidates = decided!(
            incidence.isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
            Ok
        );

        source_ray_contacts(
            candidates,
            self.source_power_basis()?.weight,
            anchor,
            direction,
            policy,
        )
    }

    /// Solves analytic-parallel circle incidence on the regular affine cell
    /// incident to one authored endpoint.
    ///
    /// Candidate roots use the same squared two-normal relation and exact
    /// branch replay as [`Self::circle_incidence`]. The first source-weight or
    /// source-speed zero terminates the cell, so no returned root crosses a
    /// projective pole or a normal-field singularity. Roots remain ordered
    /// away from the anchor. The ray carries no crossing signs. A refused
    /// row or contact buffer prevents publication of any prefix.
    pub(crate) fn circle_incidence_on_incident_ray(
        &self,
        center: &Point2,
        radius_squared: &Real,
        incident: &BezierParallelIncidentDomain2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<(BezierParameter2, Option<RealSign>)>>> {
        decided!(poll_work(), Ok);
        let anchor = incident.anchor();
        let direction = incident.direction();
        let source = self.source_power_basis()?;
        let differential = self.differential()?;
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        let equation = decided!(
            classify_resource_errors(
                CircleEquation::new(
                    &source,
                    differential,
                    center,
                    radius_squared,
                    self.distance()
                )
                .map(decided_after_work)
            )?,
            Ok
        );
        let squared = decided!(
            classify_resource_errors(
                equation
                    .squared_relation(&speed_squared)
                    .map(decided_after_work)
            )?,
            Ok
        );
        let candidate_polynomial = match polynomial_from_coefficients(squared, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                // A coincident squared carrier has no isolated fillet center;
                // deciding its selected component requires overlap topology.
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let candidates = decided!(
            candidate_polynomial
                .isolate_incident_ray_roots_with_policy(anchor, direction, policy)?,
            Ok
        );
        let candidates = decided!(
            retain_parameters_before_incident_barrier(
                candidates,
                incident.barrier(),
                direction,
                policy,
            )?,
            Ok
        );
        let mut retained = decided!(crate::storage::workspace(candidates.len()), Ok);
        for candidate in candidates {
            if decided!(equation.selected_radial_sign(&candidate, policy)?, Ok).is_some() {
                retained.push((candidate, None));
            }
        }
        Ok(decided_after_work(retained))
    }

    /// Solve circle incidence while retaining the sign of the radial
    /// derivative along increasing source parameter. Reuse represented
    /// tangent contacts certified by exact offset-join construction.
    ///
    /// Tangency makes each supplied parameter a root of the squared eliminant
    /// with multiplicity at least two. Exact synthetic division removes those
    /// known factors before Sturm isolation, avoiding a request that the scalar
    /// layer rediscover nested-radical cancellation. A crossing sign of
    /// zero means the radial derivative vanishes. An absent sign leaves
    /// that derivative undecided. Neither determines the order of contact.
    /// Refused crossing storage discards the entire contact sequence.
    pub(crate) fn circle_incidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        certified_tangent_parameters: &[(Real, u8)],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<(BezierParameter2, Option<RealSign>)>>> {
        let contacts = decided!(
            self.circle_incidence_with_point_evidence(
                center,
                radius_squared,
                range,
                certified_tangent_parameters,
                policy,
            )?,
            Ok
        );
        let mut crossings = decided!(crate::storage::workspace(contacts.len()), Ok);
        crossings.extend(
            contacts
                .into_iter()
                .map(|contact| (contact.parameter, contact.radial_crossing_sign)),
        );
        Ok(decided_after_work(crossings))
    }

    /// Find circle contacts on the selected parallel range, retaining exact points
    /// when the circular shortcut constructs them. Ordinary declines use the
    /// tangent-field solver. A zero supplied multiplicity leaves incidence unresolved.
    /// Both paths require storage for every contact before publication.
    pub(crate) fn circle_incidence_with_point_evidence(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        certified_tangent_parameters: &[(Real, u8)],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<BezierParallelCircleIncidence2>>> {
        if certified_tangent_parameters
            .iter()
            .any(|(_, multiplicity)| *multiplicity == 0)
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
        }
        if let Some(contacts) = decided!(
            crate::policy::optional_specialization(self.retained_circular_source_incidence(
                center,
                radius_squared,
                range,
                policy
            )?),
            Ok
        ) {
            return Ok(Classification::Decided(contacts));
        }
        let crossings = decided!(
            self.circle_incidence_with_tangent_field(
                center,
                radius_squared,
                range,
                certified_tangent_parameters,
                None,
                policy,
            )?,
            Ok
        );
        let mut contacts = decided!(crate::storage::workspace(crossings.len()), Ok);
        contacts.extend(
            crossings
                .into_iter()
                .map(
                    |(parameter, radial_crossing_sign)| BezierParallelCircleIncidence2 {
                        parameter,
                        radial_crossing_sign,
                        point: None,
                    },
                ),
        );
        Ok(decided_after_work(contacts))
    }

    /// Isolate finite circle contacts using the supplied tangent field or source
    /// hodograph. Check the weight and speed, select the signed normal sheet and retain
    /// available radial derivative signs. Preserve certified tangencies after deflation.
    /// The certificate list gives lower bounds on multiplicities in the
    /// squared relation. A zero distance without certificates needs
    /// only the source equation, even at stationary parameters. To use
    /// supplied multiplicities at zero distance, first certify nonzero
    /// speed before halving the orders. A work or storage denial stops
    /// even an optional multiplicity or derivative test.
    pub(super) fn circle_incidence_with_tangent_field(
        &self,
        center: &Point2,
        radius_squared: &Real,
        range: &CurveParameterRange2,
        certified_tangent_parameters: &[(Real, u8)],
        tangent_field: Option<&BezierAnalyticParallelTangentField2>,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Vec<(BezierParameter2, Option<RealSign>)>>> {
        decided!(poll_work(), Ok);
        let zero_distance = self.distance().zero_status() == ZeroKnowledge::Zero;
        if zero_distance && certified_tangent_parameters.is_empty() {
            let (equation, roots) = decided!(
                self.finite_source_circle_roots(center, radius_squared, range, policy)?,
                Ok
            );
            let mut contacts = decided!(storage::workspace(roots.len()), Ok);
            if !roots.is_empty() {
                let derivative = decided!(
                    coefficient_storage(polynomial_derivative(equation.coefficients())),
                    Ok
                );
                for root in roots {
                    // At a root the affine radial derivative is A′/W²,
                    // including when the source velocity vanishes.
                    let sign = decided!(
                        optional_predicate(signed_coefficients_at_parameter(
                            &derivative,
                            &root,
                            policy
                        )?),
                        Ok
                    );
                    contacts.push((root, sign));
                }
            }
            return Ok(decided_after_work(contacts));
        }
        let source = self.source_power_basis()?;
        let regularized_differential = tangent_field
            .map(BezierParallelDifferential2::from_field)
            .transpose()?;
        let differential = match regularized_differential.as_ref() {
            Some(differential) => differential,
            None => self.differential()?,
        };
        let speed_squared = parallel_speed_squared_polynomial(differential)?;
        for coefficients in source
            .weight
            .into_iter()
            .chain(Some(speed_squared.as_slice()))
        {
            match polynomial_is_nonzero_on_parameter_range(coefficients, range, policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => {
                    return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
                }
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
        }
        let domain = CurveParameterDomain2::new(range, None);
        let equation = decided!(
            classify_resource_errors(
                CircleEquation::new(
                    &source,
                    differential,
                    center,
                    radius_squared,
                    self.distance()
                )
                .map(decided_after_work)
            )?,
            Ok
        );
        // A zero offset is the source itself. Its unsquared radial equation
        // already owns every circle contact and its oriented derivative;
        // squaring would double roots and discard transverse sign evidence.
        let radial_derivative = zero_distance
            .then(|| polynomial_derivative(&equation.radial))
            .transpose()?;
        let mut eliminant = if zero_distance {
            decided!(storage::copy(&equation.radial), Ok)
        } else {
            decided!(
                classify_resource_errors(
                    equation
                        .squared_relation(&speed_squared)
                        .map(decided_after_work)
                )?,
                Ok
            )
        };
        let mut certified_parameters: Vec<(&Real, u8)> = decided!(
            crate::storage::workspace(certified_tangent_parameters.len()),
            Ok
        );
        for (parameter, multiplicity) in certified_tangent_parameters {
            if *multiplicity == 0 {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            // Speed is nonzero on this domain, so a certified multiplicity
            // m in radial^2 * speed^2 gives ceil(m/2) in the radial equation.
            let multiplicity = if zero_distance {
                multiplicity.div_ceil(2)
            } else {
                *multiplicity
            };
            if let Some(index) = certified_parameters
                .iter()
                .position(|(retained, _)| *retained == parameter)
            {
                let previous_multiplicity = certified_parameters[index].1;
                if previous_multiplicity >= multiplicity {
                    continue;
                }
                for _ in previous_multiplicity..multiplicity {
                    eliminant = decided!(deflate_at_root(&eliminant, parameter), Ok);
                }
                certified_parameters[index].1 = multiplicity;
                continue;
            }
            for _ in 0..multiplicity {
                eliminant = decided!(deflate_at_root(&eliminant, parameter), Ok);
            }
            certified_parameters.push((parameter, multiplicity));
        }
        let candidate_polynomial = match polynomial_from_coefficients(eliminant, policy)? {
            Classification::Decided(Some(polynomial)) => polynomial,
            Classification::Decided(None) => {
                return Ok(Classification::Uncertain(UncertaintyReason::Boundary));
            }
            Classification::Uncertain(reason) => {
                return Ok(Classification::Uncertain(reason));
            }
        };
        let candidates = decided!(domain.finite_roots(&candidate_polynomial, policy)?, Ok);
        // The batch cannot report uncertainty per root if it could
        // not reserve the classification list. Preserve that refusal
        // on the same channel as an individual blocked proof.
        let simple_roots =
            match candidate_polynomial.simple_root_classifications(&candidates, policy) {
                Ok(roots) => roots,
                Err(CurveError::Blocked { reason }) if reason.is_resource_failure() => {
                    return Ok(Classification::Uncertain(reason));
                }
                Err(error) => return Err(error),
            };
        let candidate_derivative = polynomial_derivative(candidate_polynomial.coefficients())?;
        let mut retained = decided!(
            crate::storage::workspace(candidates.len().saturating_add(certified_parameters.len())),
            Ok
        );
        for (candidate, simple_root) in candidates.into_iter().zip(simple_roots) {
            let simple_root = decided!(optional_predicate(simple_root), Ok);
            if let Some(radial_sign) =
                decided!(equation.selected_radial_sign(&candidate, policy)?, Ok)
            {
                let radial_crossing_sign = if let Some(derivative) = &radial_derivative {
                    // At incidence, d(|P-C|^2-R^2)/dt = radial'/weight^2.
                    // The denominator is positive even for a negative gauge.
                    decided!(
                        optional_predicate(signed_coefficients_at_parameter(
                            derivative, &candidate, policy
                        )?),
                        Ok
                    )
                } else if simple_root == Some(true) && radial_sign != RealSign::Zero {
                    let derivative_sign = match signed_coefficients_at_parameter(
                        &candidate_derivative,
                        &candidate,
                        policy,
                    )? {
                        Classification::Decided(
                            sign @ (RealSign::Positive | RealSign::Negative),
                        ) => sign,
                        Classification::Decided(RealSign::Zero) => {
                            return Err(CurveError::Topology(
                                "a certified simple circle-incidence root had zero derivative"
                                    .into(),
                            ));
                        }
                        Classification::Uncertain(reason) => {
                            return Ok(Classification::Uncertain(reason));
                        }
                    };
                    let mut squared_derivative_sign = derivative_sign;
                    for (deflated_parameter, multiplicity) in &certified_parameters {
                        if multiplicity % 2 == 0 {
                            continue;
                        }
                        match candidate.cmp_by_refinement_with_policy(
                            &BezierParameter2::Exact((*deflated_parameter).clone()),
                            policy,
                        )? {
                            Classification::Decided(std::cmp::Ordering::Less) => {
                                squared_derivative_sign = match squared_derivative_sign {
                                    RealSign::Positive => RealSign::Negative,
                                    RealSign::Negative => RealSign::Positive,
                                    RealSign::Zero => unreachable!(
                                        "a simple quotient root has nonzero derivative"
                                    ),
                                };
                            }
                            Classification::Decided(std::cmp::Ordering::Greater) => {}
                            Classification::Decided(std::cmp::Ordering::Equal) => {
                                return Err(CurveError::Topology(
                                        "a residual circle-incidence root duplicated a deflated tangent"
                                            .into(),
                                    ));
                            }
                            Classification::Uncertain(reason) => {
                                return Ok(Classification::Uncertain(reason));
                            }
                        }
                    }
                    Some(if squared_derivative_sign == radial_sign {
                        RealSign::Positive
                    } else {
                        RealSign::Negative
                    })
                } else if simple_root == Some(false) && radial_sign != RealSign::Zero {
                    // The other speed sheet is nonzero when radial != 0.
                    // A repeated norm root therefore proves zero radial
                    // derivative on the selected sheet. Retain this as a
                    // tangent certificate only on a regular target branch;
                    // a zero offset derivative needs its one-sided frame.
                    let scale = policy.strict_predicate_pass(|| {
                        self.parallel_derivative_scale_sign(&candidate.clone().into(), policy)
                    })?;
                    match decided!(optional_predicate(scale), Ok) {
                        Some(RealSign::Positive | RealSign::Negative) => Some(RealSign::Zero),
                        Some(RealSign::Zero) | None => None,
                    }
                } else {
                    None
                };
                retained.push((candidate, radial_crossing_sign));
            }
        }
        for (parameter, _) in certified_parameters {
            match domain.contains_finite_parameter(&parameter.clone().into(), policy)? {
                Classification::Decided(true) => {}
                Classification::Decided(false) => continue,
                Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
            }
            let candidate = BezierParameter2::Exact(parameter.clone());
            let mut insert_at = retained.len();
            for (index, existing) in retained.iter_mut().enumerate() {
                let ordering = candidate.cmp_by_refinement_with_policy(&existing.0, policy)?;
                match ordering {
                    Classification::Decided(std::cmp::Ordering::Less) => {
                        insert_at = index;
                        break;
                    }
                    Classification::Decided(std::cmp::Ordering::Equal) => {
                        // A construction certificate is a lower bound on the
                        // contact order. If a residual factor remains at the
                        // same parameter, it is still the certified tangent,
                        // never a transverse root of the quotient.
                        *existing = (candidate.clone(), Some(RealSign::Zero));
                        insert_at = usize::MAX;
                        break;
                    }
                    Classification::Decided(std::cmp::Ordering::Greater) => {}
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
            if insert_at != usize::MAX {
                retained.insert(insert_at, (candidate, Some(RealSign::Zero)));
            }
        }
        Ok(decided_after_work(retained))
    }
}
