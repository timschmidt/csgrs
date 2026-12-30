//! Selected line coefficients pull back through retained rational image maps.

use super::selected_chord::{constant_form, coordinates, form};
use super::*;
use crate::{Axis2, BezierAlgebraicChord2, CurvePointRationalForm2};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::bivariate_first_active_degree;
use hypersolve::ordered_field_resultant::{
    BoundedOrderedFieldResultantError as OrderedFieldResultantError, OrderedFieldResultantConfig,
    resultant_bivariate_ordered_field, resultant_bivariate_perturbation_ordered_field,
};

/// A scalar rational query over a selected point, retaining its joint field.
type Form = CurvePointRationalForm2;

/// Proof state for one coordinate section of one immutable source/query/map
/// request. Only a checked zero resultant sets `zero_resultant`; the caller
/// may then enable component completion after its existing constant-image
/// proof declines. Never retain this state across requests or native replay.
#[derive(Clone, Copy, Default)]
pub(super) struct CommonSectionAttempt2 {
    /// Whether this request may spend work on component projection.
    enabled: bool,
    /// Whether this same request already proved its ordinary resultant zero.
    zero_resultant: bool,
}

impl CommonSectionAttempt2 {
    /// Permit component projection on the first attempt when ordinary elimination vanishes.
    pub(super) const fn complete() -> Self {
        Self {
            enabled: true,
            zero_resultant: false,
        }
    }

    /// Allow the fallback to reuse the original request’s zero-resultant proof.
    pub(super) fn enable(&mut self) {
        self.enabled = true;
    }
}

/// Ordered-field operations for elimination with the chord endpoint’s selected coordinates.
struct Coefficients<'a> {
    /// Point that supplies the field for lifting real constants.
    origin: &'a CurvePoint2,
}
impl hypersolve::OrderedFieldPolynomialContext<Form> for Coefficients<'_> {
    /// Propagate geometry, field and resource failures through elimination.
    type Error = ExactCurveError;
    /// Attribute a refused workspace to the mapped chord operation.
    fn storage_error(_: std::collections::TryReserveError) -> Self::Error {
        blocked(UncertaintyReason::StorageUnavailable)
    }
    /// A stopped work scope supplies no coefficient proof.
    fn work_error(_: hypersolve::work_budget::BudgetExceeded) -> Self::Error {
        blocked(UncertaintyReason::BudgetExhausted)
    }
    /// Copy both original grids and retain the shared operand graph.
    /// A refused nested row keeps its construction diagnostic.
    fn copy_coefficient(&mut self, value: &Form) -> ExactCurveResult<Form> {
        value.try_clone()
    }
    /// Lift a real value to a constant query in the selected field.
    fn constant(&mut self, value: &Real) -> ExactCurveResult<Form> {
        constant_form(self.origin, value)
    }
    /// Add both rational queries, retaining the required defining points.
    fn add(&mut self, a: &Form, b: &Form) -> ExactCurveResult<Form> {
        a.add(b)
    }
    /// Multiply both rational queries in their selected fields.
    fn multiply(&mut self, a: &Form, b: &Form) -> ExactCurveResult<Form> {
        a.multiply(b)
    }
    /// Multiply a query by an exact real scalar.
    fn scale(&mut self, value: &Form, scale: &Real) -> ExactCurveResult<Form> {
        value.scaled(scale)
    }
    /// Order the selected value against zero.
    fn sign(&mut self, value: &Form) -> ExactCurveResult<Ordering> {
        value.compare_to_real(&Real::zero())
    }
    /// Use the same exact comparison for this filter and propagate a decision failure.
    fn sign_if_separated(&mut self, value: &Form) -> ExactCurveResult<Option<Ordering>> {
        self.sign(value).map(Some)
    }
    /// Preserve the coefficient values and their original scale.
    fn normalize_positive_scale(&mut self, _: &mut [Form]) -> Result<(), Self::Error> {
        Ok(())
    }
}

/// Linear combination of three retained real-coefficient source polynomials.
/// The coefficients retain the original endpoint fields and pole guards.
fn combination(
    polynomials: [&BivariatePolynomial; 3],
    coefficients: &[Form; 3],
) -> ExactCurveResult<Vec<Vec<Form>>> {
    let rows = polynomials
        .iter()
        .map(|p| p.coefficients.len())
        .max()
        .unwrap_or(0);
    section_storage(storage::collect_exact((0..rows).map(|i| {
        let columns = polynomials
            .iter()
            .filter_map(|p| p.coefficients.get(i))
            .map(Vec::len)
            .max()
            .unwrap_or(0);
        section_storage(storage::collect_exact((0..columns).map(|j| {
            let term = |index: usize| {
                coefficients[index].scaled(
                    polynomials[index]
                        .coefficients
                        .get(i)
                        .and_then(|row| row.get(j))
                        .unwrap_or(&Real::zero()),
                )
            };
            term(0)?.add(&term(1)?)?.add(&term(2)?)
        }))?)
    }))?)
}

/// Copy the complete ragged numerator into an owned query. A failed copy
/// also blocks optional tangent evidence, so it cannot look like tangency.
fn copied_form(point: &CurvePoint2, numerator: &BivariatePolynomial) -> ExactCurveResult<Form> {
    form(point, section_storage(storage::copy_bivariate(numerator))?)
}

/// Lift every stored graph coefficient into the same selected field.
/// Reserve both levels before filling them, preserving empty rows.
fn lift_equation(
    origin: &CurvePoint2,
    equation: &BivariatePolynomial,
) -> ExactCurveResult<Vec<Vec<Form>>> {
    section_storage(storage::collect_exact(equation.coefficients.iter().map(
        |row| {
            section_storage(storage::collect_exact(
                row.iter().map(|c| constant_form(origin, c)),
            )?)
        },
    ))?)
}

/// Evaluate the source polynomials at a selected graph point before combining them
/// with the coefficients in the endpoint field.
fn evaluate(
    point: &CurvePoint2,
    polynomials: [&BivariatePolynomial; 3],
    coefficients: &[Form; 3],
) -> ExactCurveResult<Form> {
    let term = |i: usize| copied_form(point, polynomials[i])?.multiply(&coefficients[i]);
    term(0)?.add(&term(1)?)?.add(&term(2)?)
}

impl PolynomialCurveBranch2 {
    /// Section the image by the supporting line of a selected chord. Return
    /// isolated contacts or `None` when the entire selected graph maps to the
    /// line. The caller must clip both domains and prove parameter transport.
    /// Each elimination attempt limits charged field operations and nominal
    /// Sylvester entries. Storage-only copies, tangent proofs and candidate
    /// validation have separate costs. A zero first derivative requires an
    /// oriented direction limit before reporting a signed contact.
    pub(crate) fn mapped_selected_chord_sections(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<PolynomialLineSection2>>> {
        chord.validate_policy(policy).map_err(invalid)?;
        let [ax, ay] = coordinates(chord.start())?;
        let [bx, by] = coordinates(chord.end())?;
        let dx = bx.subtract(&ax)?;
        let dy = by.subtract(&ay)?;
        // L(X,Y) = dy*X - dx*Y + dx*ay - dy*ax.
        let negative_dx = dx.scaled(&Real::from(-1))?;
        let constant = dx.multiply(&ay)?.subtract(&dy.multiply(&ax)?)?;
        let coefficients = [dy, negative_dx, constant];
        self.mapped_selected_line_sections_with_map(
            chord.start(),
            coefficients,
            true,
            policy,
            None,
            &mut CommonSectionAttempt2::complete(),
        )
    }

    /// A selected coordinate level through a foreign point uses the same
    /// line-pullback authority as generated chord incidence. It does not infer
    /// an inverse map from the point's construction graph. An unresolved
    /// common level returns Unsupported so the caller can try the other axis.
    /// Storage and work failures propagate without switching axes.
    pub(super) fn mapped_selected_axis_sections(
        &self,
        point: &CurvePoint2,
        axis: Axis2,
        map: Option<&crate::RationalMap2>,
        policy: &CurveContext,
        common: &mut CommonSectionAttempt2,
    ) -> ExactCurveResult<Vec<PolynomialLineSection2>> {
        let axis = match axis {
            Axis2::X => 0,
            Axis2::Y => 1,
        };
        let constant = |value| constant_form(point, &value);
        let mut coefficients = [
            constant(Real::zero())?,
            constant(Real::zero())?,
            coordinates(point)?[axis].scaled(&Real::from(-1))?,
        ];
        coefficients[axis] = constant(Real::one())?;
        self.mapped_selected_line_sections_with_map(
            point,
            coefficients,
            false,
            policy,
            map,
            common,
        )?
        .ok_or_else(|| blocked(UncertaintyReason::Unsupported))
    }

    /// Eliminate the ordinate in the selected endpoint field and validate candidates
    /// in the original graph. A zero on the selected branch in a projection-free
    /// interval certifies a shared line component. A zero resultant alone cannot.
    /// Reject poles of the supplied map even after cancellation. Check each
    /// image against the original line and discard the entire section list
    /// on a reported resource failure, including during tangent classification.
    fn mapped_selected_line_sections_with_map(
        &self,
        origin: &CurvePoint2,
        coefficients: [Form; 3],
        classify_tangents: bool,
        policy: &CurveContext,
        map: Option<&crate::RationalMap2>,
        common: &mut CommonSectionAttempt2,
    ) -> ExactCurveResult<Option<Vec<PolynomialLineSection2>>> {
        let (nx, wx) = self
            .mapped_coordinate_form(0, map)?
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
        let (ny, wy) = self
            .mapped_coordinate_form(1, map)?
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
        let [x, y, w] = if wx == wy {
            [nx, ny, wx]
        } else {
            [
                nx.product(&wy).map_err(row_failure)?,
                ny.product(&wx).map_err(row_failure)?,
                wx.product(&wy).map_err(row_failure)?,
            ]
        };
        let pulled = combination([&x, &y, &w], &coefficients)?;
        let equation = self.topology().geometric_equation();
        let original = lift_equation(origin, equation)?;
        let elimination_error = |error| match error {
            OrderedFieldResultantError::Coefficient(error) => error,
            OrderedFieldResultantError::OperationLimit { .. }
            | OrderedFieldResultantError::MatrixLimit { .. }
            | OrderedFieldResultantError::BudgetExhausted => {
                blocked(UncertaintyReason::BudgetExhausted)
            }
            OrderedFieldResultantError::StorageUnavailable
            | OrderedFieldResultantError::SizeOverflow => {
                blocked(UncertaintyReason::StorageUnavailable)
            }
        };
        let roots = if common.zero_resultant {
            // The same immutable request already proved this ordinary
            // projection zero. Transport that proof instead of eliminating
            // again after the caller's constant-image attempt.
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "polynomial-section",
                "reuse-zero-projection",
            );
            None
        } else {
            let report = resultant_bivariate_ordered_field(
                &original,
                &pulled,
                OrderedFieldResultantConfig::default(),
                &mut Coefficients { origin },
            )
            .map_err(elimination_error)?;
            let roots = PolynomialPoint2::selected_root_candidates(
                report.coefficients,
                self.topology().domain().first.clone(),
                self.source.fiber_config,
                policy,
            )?;
            common.zero_resultant = roots.is_none();
            roots
        };
        let roots = match roots {
            Some(roots) => roots,
            None if !common.enabled => {
                return Err(blocked(UncertaintyReason::Unsupported));
            }
            None => {
                // A graph independent of its abscissa has constant ordinate.
                // If its homogeneous image is independent too, there is no
                // isolated section. Keep the existing constant-image outcome
                // path without constructing an unnecessary perturbation.
                if bivariate_first_active_degree(equation) == 0
                    && [&x, &y, &w]
                        .into_iter()
                        .all(|p| bivariate_first_active_degree(p) == 0)
                {
                    return Err(blocked(UncertaintyReason::Unsupported));
                }
                let projection = resultant_bivariate_perturbation_ordered_field(
                    &original,
                    &pulled,
                    OrderedFieldResultantConfig::default(),
                    &mut Coefficients { origin },
                )
                .map_err(elimination_error)?
                .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
                let roots = PolynomialPoint2::selected_root_candidates(
                    projection.coefficients,
                    self.topology().domain().first.clone(),
                    self.source.fiber_config,
                    policy,
                )?
                .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
                // Choose a strict interior abscissa outside ALL projection
                // roots. At such a fiber a zero of the pulled equation can
                // only belong to a common support. The checked simple-root
                // connected slab prevents this selected graph from changing
                // between common and residual factors. A sample alone, without
                // the complete projection and slab certificate, would not
                // establish either conclusion.
                let mut end = self.range.end().clone();
                for root in &roots {
                    let parameter = coordinates(root)?[0].parameter()?;
                    if decided(
                        parameter
                            .cmp_by_refinement(self.range.start(), policy)
                            .map_err(invalid)?,
                    )?
                    .is_gt()
                        && decided(parameter.cmp_by_refinement(&end, policy).map_err(invalid)?)?
                            .is_lt()
                    {
                        end = parameter;
                    }
                }
                let gap = CurveParameterRange2::new_validated(self.range.start().clone(), end);
                let witness = decided(gap.strict_interior_scalar(policy).map_err(invalid)?)?;
                let point = self.interior_point(&witness.into(), policy)?;
                if evaluate(&point, [&x, &y, &w], &coefficients)?.compare_to_real(&Real::zero())?
                    == Ordering::Equal
                {
                    return Ok(None);
                }
                roots
            }
        };
        let source = Curve2::from_polynomial_branch(
            self.source_branch(policy)?,
            CurveOperation2::Evaluation,
        )?;
        let fx = equation
            .partial_derivative(CurveResultantParameter::First)
            .map_err(row_failure)?;
        let fy = equation
            .partial_derivative(CurveResultantParameter::Second)
            .map_err(row_failure)?;
        let partials = |axis| -> Result<_, std::collections::TryReserveError> {
            Ok([
                x.partial_derivative(axis)?,
                y.partial_derivative(axis)?,
                w.partial_derivative(axis)?,
            ])
        };
        let gx = partials(CurveResultantParameter::First).map_err(row_failure)?;
        let gy = partials(CurveResultantParameter::Second).map_err(row_failure)?;
        let mut sections = Vec::new();
        for root in roots {
            let mut parameter = coordinates(&root)?[0].parameter()?;
            let low = decided(
                parameter
                    .cmp_by_refinement(self.range.start(), policy)
                    .map_err(invalid)?,
            )?;
            let high = decided(
                parameter
                    .cmp_by_refinement(self.range.end(), policy)
                    .map_err(invalid)?,
            )?;
            if low.is_lt() || high.is_gt() {
                continue;
            }
            if low.is_eq() {
                parameter = self.range.start().clone();
            }
            if high.is_eq() {
                parameter = self.range.end().clone();
            }
            let point = source
                .point_at_with_policy(&parameter, policy)?
                .into_value();
            let mut image = if low.is_eq() {
                self.endpoints[0].clone()
            } else if high.is_eq() {
                self.endpoints[1].clone()
            } else {
                self.map_point(point.clone(), policy)?
            };
            if let Some(map) = map {
                // Elimination can propose an original map pole even when a
                // removable factor cancels. It is not a preimage.
                if copied_form(&image, map.denominator())?.compare_to_real(&Real::zero())?
                    == Ordering::Equal
                {
                    continue;
                }
                image = image.rational_image_with_policy(map, policy)?;
            }
            let [px, py] = coordinates(&image)?;
            if coefficients[0]
                .multiply(&px)?
                .add(&coefficients[1].multiply(&py)?)?
                .add(&coefficients[2])?
                .compare_to_real(&Real::zero())?
                != Ordering::Equal
            {
                continue;
            }
            // At a validated line contact, G = w*L(image). Its source
            // derivative has sign sign(w)*sign(T_image x chord_direction).
            let cross = (|| -> ExactCurveResult<Option<RealSign>> {
                if !classify_tangents {
                    return Ok(None);
                }
                let denominator = copied_form(&point, &fy)?.multiply(&copied_form(&point, &w)?)?;
                let weight = denominator.compare_to_real(&Real::zero())?;
                if weight == Ordering::Equal {
                    return Ok(None);
                }
                let a = evaluate(&point, [&gx[0], &gx[1], &gx[2]], &coefficients)?
                    .multiply(&copied_form(&point, &fy)?)?;
                let b = evaluate(&point, [&gy[0], &gy[1], &gy[2]], &coefficients)?
                    .multiply(&copied_form(&point, &fx)?)?;
                let order = a.subtract(&b)?.compare_to_real(&Real::zero())?;
                if order == Ordering::Equal {
                    // A stationary image also kills the determinant. Test the
                    // oriented limit in world coordinates, with no further
                    // weight correction. Axis-only requests returned above.
                    let tangent = self.tangent_at_source(&point, &parameter, policy)?;
                    let [tx, ty] = coordinates(&tangent.direction_image()?)?;
                    let order = coefficients[0]
                        .multiply(&tx)?
                        .add(&coefficients[1].multiply(&ty)?)?
                        .compare_to_real(&Real::zero())?;
                    return Ok(Some(curve_vector::order_sign(order)));
                }
                let sign = curve_vector::order_sign(order);
                Ok(Some(if weight == Ordering::Less {
                    negate(sign)
                } else {
                    sign
                }))
            })();
            let cross = crate::error::optional_exact_proof(cross)?.flatten();
            section_storage(storage::push(
                &mut sections,
                PolynomialLineSection2 {
                    parameter,
                    point: image,
                    cross,
                },
            ))?;
        }
        Ok(Some(sections))
    }
}

/// Check refusal, replay and exact image selection through mapped sections.
#[cfg(test)]
#[path = "polynomial_curve_mapped_chord_tests.rs"]
mod tests;
