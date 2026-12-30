//! Sections by a finite line whose endpoints retain selected point fields.

use super::*;
use crate::{BezierAlgebraicChord2, CurvePointRationalForm2};
use hypersolve::BivariatePolynomial;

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

/// Evaluate a bivariate numerator over the selected point with unit denominator.
/// The returned query retains its source and propagates construction errors.
pub(super) fn form(point: &CurvePoint2, numerator: BivariatePolynomial) -> ExactCurveResult<Form> {
    point.rational_form(
        numerator,
        section_storage(storage::first_variable(&[Real::one()]))?,
    )
}

/// Lift a real coefficient without losing the selected point's field.
/// A refused numerator or unit denominator stops the section.
pub(super) fn constant_form(point: &CurvePoint2, value: &Real) -> ExactCurveResult<Form> {
    form(
        point,
        section_storage(storage::first_variable(std::slice::from_ref(value)))?,
    )
}

/// Store the monomial ax with the absent constant row kept empty.
/// Chord and circle recipes retain this ragged layout through replay.
pub(super) fn x_term(a: Real) -> ExactCurveResult<BivariatePolynomial> {
    section_storage(storage::bivariate_rows([&[][..], &[a]].into_iter()))
}

/// Return x and y as queries on the same selected point. Either query can fail.
pub(super) fn coordinates(point: &CurvePoint2) -> ExactCurveResult<[Form; 2]> {
    Ok([
        form(point, x_term(Real::one())?)?,
        form(
            point,
            section_storage(storage::coordinate_grid(crate::Axis2::Y))?,
        )?,
    ])
}

/// Multiply an ascending coefficient vector by a₀ + a₁t using selected-field
/// arithmetic. Reuse the owned row, carrying the preceding a₁ product
/// forward until its a₀ counterpart is available. Keep the final slot
/// even for a zero leading term. A refusal discards the entire row.
fn times_linear(mut values: Vec<Form>, linear: [&Form; 2]) -> ExactCurveResult<Vec<Form>> {
    if values.is_empty() {
        return Ok(values);
    }
    section_storage(storage::reserve_for_append(&mut values, 1))?;
    let (first, rest) = values.split_first_mut().expect("nonempty coefficient row");
    let constant = first.multiply(linear[0])?;
    let mut carry = first.multiply(linear[1])?;
    *first = constant;
    for value in rest {
        let coefficient = carry.add(&value.multiply(linear[0])?)?;
        carry = value.multiply(linear[1])?;
        *value = coefficient;
    }
    values.push(carry);
    Ok(values)
}

/// Horner substitution uses the existing common-field query arithmetic. The
/// resulting coefficients retain the original selected endpoint dependencies.
fn substitute(
    equation: &BivariatePolynomial,
    origin: &CurvePoint2,
    x: [&Form; 2],
    y: [&Form; 2],
) -> ExactCurveResult<Vec<Form>> {
    let mut result = Vec::<Form>::new();
    for row in equation.coefficients.iter().rev() {
        result = times_linear(result, x)?;
        let mut substituted = Vec::<Form>::new();
        for coefficient in row.iter().rev() {
            substituted = times_linear(substituted, y)?;
            let constant = constant_form(origin, coefficient)?;
            if let Some(existing) = substituted.first_mut() {
                *existing = existing.add(&constant)?;
            } else {
                section_storage(storage::push(&mut substituted, constant))?;
            }
        }
        if result.is_empty() {
            result = substituted;
            continue;
        }
        for (index, coefficient) in substituted.into_iter().enumerate() {
            if let Some(existing) = result.get_mut(index) {
                *existing = existing.add(&coefficient)?;
            } else {
                section_storage(storage::push(&mut result, coefficient))?;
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
        PolynomialPoint2::from_queries(forms.each_ref().map(Form::recipe), policy)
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
        let rows = &self.topology().graph_equation().coefficients;
        let mut section = section_storage(storage::workspace(rows.len()))?;
        section.extend(
            rows.iter()
                .map(|row| row.first().cloned().unwrap_or_else(Real::zero)),
        );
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

    /// Pull the chord back through a certified similarity, including the
    /// identity. A general rational image needs [`Self::mapped_selected_chord_sections`].
    /// A proved common component returns `None` for overlap resolution.
    /// Discrete roots of the substituted equation are isolated on the closed
    /// chord. When the equation vanishes on another component, collinear
    /// branch endpoints are candidates. The caller clips to the active chord.
    /// Where Fy is nonzero, the graph direction has first component one.
    /// A similarity preserves its nonzero length up to scale, so a zero
    /// determinant certifies tangency. Reflection flips a nonzero sign.
    /// A singular or undecided contact can lack this evidence.
    /// Refused coefficient, derivative or contact storage blocks the whole
    /// section, including an optional separation or tangent proof.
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
                Some(transform) => CurvePoint2::from(
                    BezierSimilarityPoint2::new(
                        point.clone(),
                        transform.inverse().map_err(invalid)?,
                        policy,
                    )
                    .map_err(invalid)?,
                ),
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
        let equation = self.topology().graph_equation();
        let fx = equation
            .partial_derivative(CurveResultantParameter::First)
            .map_err(row_failure)?;
        let fy = equation
            .partial_derivative(CurveResultantParameter::Second)
            .map_err(row_failure)?;
        let tangent = |point: &CurvePoint2| -> ExactCurveResult<Option<RealSign>> {
            let local = local(point)?;
            let fy = form(&local, section_storage(storage::copy_bivariate(&fy))?)?;
            if fy.compare_to_real(&Real::zero())? == Ordering::Equal {
                return Ok(None);
            }
            let sign = form(&local, section_storage(storage::copy_bivariate(&fx))?)?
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
                Ok(Some(section_storage(storage::singleton(
                    PolynomialLineSection2 {
                        parameter,
                        point: point.clone(),
                        cross: Some(cross),
                    },
                ))?))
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
            [&ax, &dx],
            [&ay, &dy],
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
                    section_storage(storage::push(
                        &mut sections,
                        PolynomialLineSection2 {
                            parameter: parameter.clone(),
                            point: point.clone(),
                            cross: None,
                        },
                    ))?;
                }
            }
            return Ok(Some(sections));
        };
        let mut sections = Vec::new();
        for root in roots {
            let [t, _] = coordinates(&root)?;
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
            section_storage(storage::push(
                &mut sections,
                PolynomialLineSection2 {
                    parameter,
                    point,
                    cross,
                },
            ))?;
        }
        Ok(Some(sections))
    }
}

/// Refusals during substitution and clipping must leave both operands reusable.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::{interrupt_growth, refuse_workspace_for};
    use crate::test_support::{
        assert_same_point, assert_storage_blocker as blocked_at, bivariate as p,
        check_rational_dispatch as trace, decided_ok, point, polynomial_diagonal,
    };
    use CurveOperation2::Evaluation;

    /// Multiply (1+2t+3t²) by (1+2t) and keep the last slot even
    /// when the slope vanishes. A refused extension loses no source.
    #[test]
    fn chord_linear_row() {
        let origin = point(1, 2).into();
        let constant = |n| form(&origin, p(&[&[n]])).unwrap();
        let x = [constant(1), constant(2)];
        let row = || vec![constant(1), constant(2), constant(3)];
        let product = || times_linear(row(), x.each_ref());
        blocked_at(interrupt_growth::<Form, _>(0, None, product), Evaluation);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let result = trace((0, 23), || {
                crate::evaluate_under(policy.predicate_policy(), product)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(result.len(), 4);
            for (value, n) in result.iter().zip([1, 4, 7, 6]) {
                assert_eq!(value.compare_to_real(&n.into()).unwrap(), Ordering::Equal);
            }
        }
        let padded = times_linear(row(), [&x[0], &constant(0)]).unwrap();
        assert_eq!(padded.len(), 4);
        assert_eq!(
            padded[3].compare_to_real(&Real::zero()).unwrap(),
            Ordering::Equal
        );
        assert!(times_linear(Vec::new(), x.each_ref()).unwrap().is_empty());
    }

    /// For x = 1+2t and y = 2+3t, y²−x has ascending coefficients
    /// 3,10,9. Refuse each row start before merging unequal rows.
    #[test]
    fn chord_substitution_rows() {
        let origin = point(1, 2).into();
        let constant = |v| form(&origin, p(&[&[v]])).unwrap();
        let x = [constant(1), constant(2)];
        let y = [constant(2), constant(3)];
        let equation = p(&[&[0, 0, 1], &[-1]]);
        let build = || substitute(&equation, &origin, x.each_ref(), y.each_ref());
        for skip in 0..2 {
            blocked_at(interrupt_growth::<Form, _>(skip, None, build), Evaluation);
        }
        blocked_at(refuse_workspace_for::<Vec<Real>, _>(1, build), Evaluation);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let result = trace((0, 33), || {
                crate::evaluate_under(policy.predicate_policy(), build)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(result.len(), 3);
            for (value, n) in result.iter().zip([3, 10, 9]) {
                assert_eq!(value.compare_to_real(&n.into()).unwrap(), Ordering::Equal);
            }
        }
    }

    /// Intersect y = x first with a vertical chord, then with a chord
    /// meeting the right endpoint alone. Both publication paths must
    /// propagate refusal and preserve the oriented crossing on retry.
    #[test]
    fn chord_section_contacts() {
        let curve = polynomial_diagonal();
        let branch = curve.polynomial_branch().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (interior, a, b, n, sign) in [
                (true, point(0, -1), point(0, 1), 0, RealSign::Positive),
                (false, point(1, 1), point(2, 1), 1, RealSign::Negative),
            ] {
                let chord = decided_ok(BezierAlgebraicChord2::try_new(a.into(), b.into(), &policy));
                let cut = || branch.selected_chord_sections(&chord, &policy);
                let refused = if interior {
                    interrupt_growth::<PolynomialLineSection2, _>(0, None, cut)
                } else {
                    refuse_workspace_for::<PolynomialLineSection2, _>(1, cut)
                };
                blocked_at(refused, Evaluation);
                let counts = if interior { (3, 85) } else { (18, 60) };
                let cuts = trace(counts, || {
                    crate::evaluate_under(policy.predicate_policy(), cut)
                })
                .certified()
                .unwrap()
                .unwrap()
                .unwrap();
                let [section] = cuts.as_slice() else {
                    panic!("one intersection")
                };
                assert_eq!(section.cross, Some(sign));
                assert_eq!(
                    section.parameter.compare(&Real::from(n).into()).unwrap(),
                    Ordering::Equal
                );
                assert_same_point(&section.point, &point(n, n).into(), &policy);
                assert_same_point(
                    &section.point,
                    &curve.point_at(&section.parameter).unwrap(),
                    &policy,
                );
            }
        }
    }

    /// The graph y = x⁶ + 1/2 stays strictly above the chord y = −1.
    /// Its optional separator proof must propagate a refused seven-term
    /// restriction F(x,0) before a retry proves the empty section.
    #[test]
    fn chord_axis_separation_row() {
        let graph =
            crate::test_support::polynomial_graph(&[&[-1, 2], &[], &[], &[], &[], &[], &[-2]]);
        let branch = graph.polynomial_branch().unwrap();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let chord = decided_ok(BezierAlgebraicChord2::try_new(
                point(-1, -1).into(),
                point(1, -1).into(),
                &policy,
            ));
            let cut = || branch.selected_chord_sections(&chord, &policy);
            blocked_at(refuse_workspace_for::<Real, _>(7, cut), Evaluation);
            let sections = trace((14, 136), || {
                crate::evaluate_under(policy.predicate_policy(), cut)
            })
            .certified()
            .unwrap()
            .unwrap()
            .unwrap();
            assert!(sections.is_empty());
        }
    }
}
