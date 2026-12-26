//! Sections by a finite line whose endpoints retain selected point fields.

use super::*;
use crate::bezier_offset::PointFormSource2;
use crate::{BezierAlgebraicChord2, CurvePointRationalForm2};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::bivariate_parameter_derivative;

/// A scalar query retaining the selected point and its rational expression.
type Form = CurvePointRationalForm2;

/// What the chord endpoint abscissas alone prove about the branch interval.
enum AbscissaSection {
    /// Further incidence or separation tests are needed.
    Unresolved,
    /// Both chord endpoints lie strictly beyond the same end of the branch range.
    Empty,
    /// The only possible contact lies at this chord endpoint.
    Endpoint(
        /// Index zero selects the start and index one selects the end.
        usize,
    ),
}

/// Store ascending powers of y in each row, with rows in ascending powers of x.
fn polynomial(rows: Vec<Vec<Real>>) -> BivariatePolynomial {
    BivariatePolynomial::new(rows)
}

/// Evaluate a bivariate numerator over the selected point with unit denominator.
/// The returned query retains its source and propagates construction errors.
pub(super) fn form(point: &CurvePoint2, numerator: BivariatePolynomial) -> ExactCurveResult<Form> {
    point.rational_form(numerator, polynomial(vec![vec![Real::one()]]))
}

/// Return x and y as queries on the same selected point. Either query can fail.
pub(super) fn coordinates(point: &CurvePoint2) -> ExactCurveResult<[Form; 2]> {
    Ok([
        form(point, polynomial(vec![vec![], vec![Real::one()]]))?,
        form(point, polynomial(vec![vec![Real::zero(), Real::one()]]))?,
    ])
}

/// Multiply an ascending coefficient vector by a₀ + a₁t using selected-field
/// arithmetic. An empty vector stays empty and arithmetic errors propagate.
fn times_linear(values: Vec<Form>, linear: &[Form; 2]) -> ExactCurveResult<Vec<Form>> {
    let mut result: Vec<Form> = Vec::new();
    for (index, value) in values.into_iter().enumerate() {
        let constant = value.multiply(&linear[0])?;
        if let Some(existing) = result.get_mut(index) {
            *existing = existing.add(&constant)?;
        } else {
            result.push(constant);
        }
        result.push(value.multiply(&linear[1])?);
    }
    Ok(result)
}

/// Horner substitution uses the existing common-field query arithmetic. The
/// resulting coefficients retain the original selected endpoint dependencies.
fn substitute(
    equation: &BivariatePolynomial,
    origin: &CurvePoint2,
    x: &[Form; 2],
    y: &[Form; 2],
) -> ExactCurveResult<Vec<Form>> {
    let mut result = Vec::<Form>::new();
    for row in equation.coefficients.iter().rev() {
        result = times_linear(result, x)?;
        let mut substituted = Vec::<Form>::new();
        for coefficient in row.iter().rev() {
            substituted = times_linear(substituted, y)?;
            let constant = form(origin, polynomial(vec![vec![coefficient.clone()]]))?;
            if let Some(existing) = substituted.first_mut() {
                *existing = existing.add(&constant)?;
            } else {
                substituted.push(constant);
            }
        }
        for (index, coefficient) in substituted.into_iter().enumerate() {
            if let Some(existing) = result.get_mut(index) {
                *existing = existing.add(&coefficient)?;
            } else {
                result.push(coefficient);
            }
        }
    }
    Ok(result)
}

/// Build a jointly selected point from both coordinate queries and their original
/// denominator guards. Attribute an undecided construction to the intersection.
fn from_queries(forms: [Form; 2], policy: &CurveContext) -> ExactCurveResult<CurvePoint2> {
    ExactCurveError::decided(
        CurveOperation2::Intersection,
        PolynomialPoint2::from_queries(
            forms.map(|form| {
                PointFormSource2::new(
                    form.source().clone(),
                    form.numerator().clone(),
                    form.denominator().clone(),
                )
            }),
            policy,
        )
        .map_err(invalid)?,
    )
}

impl PolynomialCurveBranch2 {
    /// A finite affine chord can only meet a graph where their exact source
    /// abscissa intervals overlap. A singleton overlap identifies its actual
    /// endpoint; the selected branch and tangent still need validation.
    fn abscissa_section(
        &self,
        abscissas: [&Form; 2],
        policy: &CurveContext,
    ) -> ExactCurveResult<AbscissaSection> {
        let points = [abscissas[0].parameter()?, abscissas[1].parameter()?];
        for (boundary, outside) in [
            (self.range.start(), Ordering::Less),
            (self.range.end(), Ordering::Greater),
        ] {
            let first = decided(
                points[0]
                    .cmp_by_refinement(boundary, policy)
                    .map_err(invalid)?,
            )?;
            let second = decided(
                points[1]
                    .cmp_by_refinement(boundary, policy)
                    .map_err(invalid)?,
            )?;
            if first == outside && second == outside {
                return Ok(AbscissaSection::Empty);
            }
            if first == Ordering::Equal && second == outside {
                return Ok(AbscissaSection::Endpoint(0));
            }
            if first == outside && second == Ordering::Equal {
                return Ok(AbscissaSection::Endpoint(1));
            }
        }
        Ok(AbscissaSection::Unresolved)
    }

    /// Excludes a chord strictly across the source x-axis from this selected
    /// branch. The complete native section census, not endpoint positions,
    /// proves that the branch cannot cross the separator inside its original
    /// slab. Continuity includes the closed ends in the same half-plane.
    fn separated_by_source_axis(
        &self,
        ordinates: [&Form; 2],
        policy: &CurveContext,
    ) -> ExactCurveResult<bool> {
        let zero = Real::zero();
        let side = ordinates[0].compare_to_real(&zero)?;
        if side == Ordering::Equal || ordinates[1].compare_to_real(&zero)? != side {
            return Ok(false);
        }
        let sample = coordinates(&self.checked_slab_sample()?)?[1].compare_to_real(&zero)?;
        if sample == side {
            return Ok(false);
        }
        let section = self
            .topology()
            .graph_equation()
            .coefficients
            .iter()
            .map(|row| row.first().cloned().unwrap_or_else(Real::zero))
            .collect::<Vec<_>>();
        if !polynomial_is_zero(&section, policy)? {
            let events = self.topology().events();
            let start = CurveParameter2::from(parameter(events[self.slab].parameter())?);
            let end = CurveParameter2::from(parameter(events[self.slab + 1].parameter())?);
            for root in self.section_abscissas(section)? {
                if decided(root.cmp_by_refinement(&start, policy).map_err(invalid)?)?
                    == Ordering::Greater
                    && decided(root.cmp_by_refinement(&end, policy).map_err(invalid)?)?
                        == Ordering::Less
                {
                    return Ok(false);
                }
            }
        }
        // If F(x,0) vanishes identically, y=0 is a global component. Ordered
        // simple roots cannot meet that component within this checked slab;
        // a sample on it selects that entire component. This case is not a
        // claim that the zero polynomial has no roots.
        Ok(true)
    }

    /// Section the selected branch in its source plane by the line through the
    /// chord. A proved common component returns `None` for overlap resolution.
    /// Discrete roots of the substituted equation are isolated on the closed
    /// chord. When the equation vanishes on another component, collinear
    /// branch endpoints are candidates. The caller clips to the active chord.
    /// A tangent-cross sign is optional at a singular or undecided contact.
    pub(crate) fn selected_chord_sections(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Option<Vec<PolynomialLineSection2>>> {
        // Maps certified as exact similarities give their composed affine
        // view for the source-chart query; returned interior points still
        // replay the authoritative maps through `map_point`.
        let view = decided(optional_predicate(self.certify_similarity_view()))?
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
        chord.validate_policy(policy).map_err(invalid)?;
        let local = |point: &CurvePoint2| -> ExactCurveResult<CurvePoint2> {
            Ok(match &view {
                Some(transform) => CurvePoint2::from(BezierSimilarityPoint2::new(
                    point.clone(),
                    transform.inverse().map_err(invalid)?,
                    policy,
                )),
                None => point.clone(),
            })
        };
        let start = local(chord.start())?;
        let end = local(chord.end())?;
        let [ax, ay] = coordinates(&start)?;
        let [bx, by] = coordinates(&end)?;
        let abscissa_section =
            crate::error::optional_exact_proof(self.abscissa_section([&ax, &bx], policy))?
                .unwrap_or(AbscissaSection::Unresolved);
        if matches!(abscissa_section, AbscissaSection::Empty) {
            return Ok(Some(Vec::new()));
        }
        if crate::error::optional_exact_proof(self.separated_by_source_axis([&ay, &by], policy))?
            == Some(true)
        {
            return Ok(Some(Vec::new()));
        }
        let dx = bx.subtract(&ax)?;
        let dy = by.subtract(&ay)?;
        let fx = bivariate_parameter_derivative(
            self.topology().graph_equation(),
            CurveResultantParameter::First,
        );
        let fy = bivariate_parameter_derivative(
            self.topology().graph_equation(),
            CurveResultantParameter::Second,
        );
        let tangent = |point: &CurvePoint2| -> ExactCurveResult<Option<RealSign>> {
            let local = local(point)?;
            let fy = form(&local, fy.clone())?;
            if fy.compare_to_real(&Real::zero())? == Ordering::Equal {
                return Ok(None);
            }
            let sign = form(&local, fx.clone())?
                .multiply(&dx)?
                .add(&fy.multiply(&dy)?)?
                .multiply(&fy)?
                .compare_to_real(&Real::zero())?;
            let sign = match sign {
                Ordering::Less => RealSign::Negative,
                Ordering::Equal => RealSign::Zero,
                Ordering::Greater => RealSign::Positive,
            };
            Ok(Some(
                if view.as_ref().is_some_and(|t| t.reverses_orientation()) {
                    negate(sign)
                } else {
                    sign
                },
            ))
        };
        if let AbscissaSection::Endpoint(index) = abscissa_section {
            let point = [chord.start(), chord.end()][index];
            let boundary_section = || -> ExactCurveResult<Option<Vec<PolynomialLineSection2>>> {
                let Some(parameter) = self.point_parameter(point, policy)? else {
                    return Ok(Some(Vec::new()));
                };
                let Some(cross) = tangent(point)? else {
                    // At a singular boundary the complete component route
                    // may establish stronger evidence; retain that route.
                    return Ok(None);
                };
                Ok(Some(vec![PolynomialLineSection2 {
                    parameter,
                    point: point.clone(),
                    cross: Some(cross),
                }]))
            };
            if let Some(sections) =
                crate::error::optional_exact_proof(boundary_section())?.flatten()
            {
                return Ok(Some(sections));
            }
        }
        let coefficients = substitute(
            self.topology().graph_equation(),
            &start,
            &[ax.clone(), dx.clone()],
            &[ay.clone(), dy.clone()],
        )?;
        let roots = PolynomialPoint2::selected_root_candidates(
            coefficients,
            [Real::zero(), Real::one()],
            self.source.fiber_config,
            policy,
        )?;
        let collinear = |point: &CurvePoint2| -> ExactCurveResult<bool> {
            let [x, y] = coordinates(point)?;
            Ok(dx
                .multiply(&y.subtract(&ay)?)?
                .subtract(&dy.multiply(&x.subtract(&ax)?)?)?
                .compare_to_real(&Real::zero())?
                == Ordering::Equal)
        };
        let Some(roots) = roots else {
            // A global line component and the complete open-slab certificate
            // prove support identity when the selected sample lies on it.
            // Otherwise a simple graph root cannot meet that component in the
            // open slab: only the two selected boundaries can be contacts.
            if collinear(&self.checked_slab_sample()?)? {
                return Ok(None);
            }
            let mut sections = Vec::new();
            for (parameter, point) in [self.range.start(), self.range.end()]
                .into_iter()
                .zip(&self.endpoints)
            {
                if collinear(&local(point)?)? {
                    sections.push(PolynomialLineSection2 {
                        parameter: parameter.clone(),
                        point: point.clone(),
                        cross: None,
                    });
                }
            }
            return Ok(Some(sections));
        };
        let mut sections = Vec::new();
        for root in roots {
            let t = coordinates(&root)?[0].clone();
            let point = if t.compare_to_real(&Real::zero())? == Ordering::Equal {
                chord.start().clone()
            } else if t.compare_to_real(&Real::one())? == Ordering::Equal {
                chord.end().clone()
            } else {
                self.map_point(
                    from_queries(
                        [ax.add(&dx.multiply(&t)?)?, ay.add(&dy.multiply(&t)?)?],
                        policy,
                    )?,
                    policy,
                )?
            };
            let Some(parameter) = self.point_parameter(&point, policy)? else {
                continue;
            };
            let cross = crate::error::optional_exact_proof(tangent(&point))?.flatten();
            sections.push(PolynomialLineSection2 {
                parameter,
                point,
                cross,
            });
        }
        Ok(Some(sections))
    }
}
