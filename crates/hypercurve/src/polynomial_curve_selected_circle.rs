//! Circle charts retain their exact center as coefficient queries.

use super::selected_chord::{form, x_term};
use super::*;
use crate::{CurvePointDefinition2, CurvePointRationalForm2};
use hypersolve::BivariatePolynomial;
use hypersolve::bivariate_arithmetic::bivariate_active_total_degree;
use hypersolve::tensor_resultant::DenseTensorPolynomial as Tensor;

/// Require a checked construction in the active work scope. A refused charge
/// blocks with its work receipt. Otherwise absence means the construction is unsupported.
fn available<T>(value: Option<T>) -> ExactCurveResult<T> {
    decided(crate::policy::decided_after_work(value))?
        .ok_or_else(|| blocked(UncertaintyReason::Unsupported))
}

/// Every chart tensor has axes (center x, center y, t). Inputs have valid
/// nonempty rows, all arithmetic has matching rank and no operation divides.
/// After the work check, a missing tensor therefore means its shape or
/// coefficient storage could not be represented or allocated.
fn tensor(result: Option<Tensor>) -> ExactCurveResult<Tensor> {
    decided(crate::policy::decided_after_work(result))?
        .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))
}

/// Reserve the identity and every power through the active total degree.
/// A failed product discards the prefix and preserves a coefficient or work
/// limit separately from refusal of the table or its tensor storage.
fn powers(value: &Tensor, degree: usize) -> ExactCurveResult<Vec<Tensor>> {
    let length = degree
        .checked_add(1)
        .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
    let mut powers = section_storage(storage::workspace(length))?;
    powers.push(tensor(Tensor::from_axis_polynomial(3, 0, &[Real::one()]))?);
    for index in 0..degree {
        powers.push(tensor(powers[index].multiply(value))?);
    }
    Ok(powers)
}

/// Substitute the circle chart into the branch equation and clear (1 + t²) to its
/// active total degree. Retain the resulting ascending coefficients in t as
/// polynomial queries of the same selected center. The left chart negates the
/// horizontal radius. Failure to construct the tensor or query blocks the section.
fn coefficients(
    equation: &BivariatePolynomial,
    center: &CurvePoint2,
    radius: &Real,
    left: bool,
) -> ExactCurveResult<Vec<CurvePointRationalForm2>> {
    let degree = available(bivariate_active_total_degree(equation))?;
    let cx = tensor(Tensor::from_axis_polynomial(3, 0, &[0.into(), 1.into()]))?;
    let cy = tensor(Tensor::from_axis_polynomial(3, 1, &[0.into(), 1.into()]))?;
    let w = tensor(Tensor::from_axis_polynomial(
        3,
        2,
        &[1.into(), 0.into(), 1.into()],
    ))?;
    let dx = tensor(Tensor::from_axis_polynomial(
        3,
        2,
        &[1.into(), 0.into(), (-1).into()],
    ))?;
    let dy = tensor(Tensor::from_axis_polynomial(3, 2, &[0.into(), 2.into()]))?;
    let radial_x = if left {
        -radius.clone()
    } else {
        radius.clone()
    };
    let x = tensor(tensor(cx.multiply(&w))?.add(&tensor(dx.scale(&radial_x))?))?;
    let y = tensor(tensor(cy.multiply(&w))?.add(&tensor(dy.scale(radius))?))?;
    let xp = powers(&x, degree)?;
    let yp = powers(&y, degree)?;
    let wp = powers(&w, degree)?;
    let mut result = tensor(Tensor::from_axis_polynomial(3, 0, &[Real::zero()]))?;
    for (i, row) in equation.coefficients.iter().enumerate() {
        for (j, coefficient) in row.iter().enumerate() {
            if coefficient.zero_status() == hyperreal::ZeroKnowledge::Zero {
                continue;
            }
            let remaining = available(degree.checked_sub(i).and_then(|d| d.checked_sub(j)))?;
            let term = tensor(tensor(xp[i].multiply(&yp[j]))?.multiply(&wp[remaining]))?;
            result = tensor(result.add(&tensor(term.scale(coefficient))?))?;
        }
    }
    let shape = result.dimensions();
    let mut coefficients = section_storage(storage::workspace(shape[2]))?;
    for power in 0..shape[2] {
        let mut rows = section_storage(storage::workspace(shape[0]))?;
        for i in 0..shape[0] {
            let mut row = section_storage(storage::workspace(shape[1]))?;
            row.extend((0..shape[1]).map(|j| {
                result
                    .coefficient(&[i, j, power])
                    .expect("validated tensor shape")
                    .clone()
            }));
            rows.push(row);
        }
        coefficients.push(form(center, BivariatePolynomial::new(rows))?);
    }
    Ok(coefficients)
}

/// Recover the selected point at chart parameter t with horizontal displacement
/// ±r(1 − t²)/(1 + t²) and vertical displacement 2rt/(1 + t²). The joint
/// construction retains the chart root, center and denominator dependencies.
fn point_on_circle(
    center: &CurvePoint2,
    radius: &Real,
    parameter: &CurvePoint2,
    left: bool,
    policy: &CurveContext,
) -> ExactCurveResult<CurvePoint2> {
    let quadratic = |leading| {
        section_storage(storage::bivariate_rows(
            [[Real::one()].as_slice(), &[], &[leading]].into_iter(),
        ))
    };
    let denominator = quadratic(Real::one())?;
    let dx = parameter
        .rational_form(
            quadratic((-1).into())?,
            section_storage(storage::copy_bivariate(&denominator))?,
        )?
        .scaled(&if left {
            -radius.clone()
        } else {
            radius.clone()
        })?;
    let dy = parameter
        .rational_form(x_term(2.into())?, denominator)?
        .scaled(radius)?;
    let x = form(center, x_term(Real::one())?)?.add(&dx)?;
    let y = form(
        center,
        section_storage(storage::coordinate_grid(crate::Axis2::Y))?,
    )?
    .add(&dy)?;
    // These live queries already retain their admitted source selections.
    // The joint constructor checks both original denominators and preserves
    // their common field. Replaying each source here would duplicate that
    // construction graph before the very next incidence predicate.
    ExactCurveError::decided(
        CurveOperation2::Construction,
        PolynomialPoint2::from_queries([x.recipe(), y.recipe()], policy).map_err(invalid)?,
    )
}
impl PolynomialCurveBranch2 {
    /// Intersect a positive-radius world-space circle with this selected branch.
    /// Pull the center and radius back through the branch’s certified similarity
    /// view, including admitted rational maps. Other maps return an unsupported
    /// blocker. Solve both rational semicircle charts on [−1, 1]. The right chart owns both
    /// seam endpoints. Map candidates back and check branch membership before
    /// returning source parameters and world points. A whole chart component
    /// requires an overlap solver and yields an unsupported blocker.
    /// Refused chart rows or contact storage discard both charts, even
    /// after some contacts have already been selected.
    pub(crate) fn selected_circle_sections(
        &self,
        center: &CurvePoint2,
        radius: &Real,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<(CurveParameter2, CurvePoint2)>> {
        let view = available(decided(optional_predicate(self.certify_similarity_view()))?)?;
        match crate::classify::compare_reals(radius, &Real::zero(), policy) {
            Some(Ordering::Greater) => {}
            Some(_) => return Err(invalid(CurveError::InvalidBezierAlgebraicParameter)),
            None => return Err(blocked(UncertaintyReason::Ordering)),
        }
        let (local_center, local_radius) = match &view {
            Some(transform) => {
                let inverse = transform.inverse().map_err(invalid)?;
                let center = CurvePointDefinition2::Similarity {
                    source: center.clone(),
                    transform: inverse,
                }
                .into_point()?;
                (
                    center,
                    (radius / transform.scale()).map_err(|cause| invalid(cause.into()))?,
                )
            }
            None => (center.clone(), radius.clone()),
        };
        let mut contacts = Vec::new();
        for left in [false, true] {
            let coefficients = coefficients(
                self.topology().graph_equation(),
                &local_center,
                &local_radius,
                left,
            )?;
            let roots = PolynomialPoint2::selected_root_candidates(
                coefficients,
                [(-1).into(), 1.into()],
                self.source.fiber_config,
                policy,
            )?
            .ok_or_else(|| blocked(UncertaintyReason::Unsupported))?;
            for root in roots {
                if left {
                    let t = form(&root, x_term(Real::one())?)?;
                    if t.compare_to_real(&Real::from(-1))? == Ordering::Equal
                        || t.compare_to_real(&Real::one())? == Ordering::Equal
                    {
                        continue;
                    }
                }
                let local = point_on_circle(&local_center, &local_radius, &root, left, policy)?;
                let point = self.map_point(local, policy)?;
                if let Some(parameter) = self.point_parameter(&point, policy)? {
                    section_storage(storage::push(&mut contacts, (parameter, point)))?;
                }
            }
        }
        Ok(contacts)
    }
}

#[cfg(test)]
/// Check circle cuts, tangent seam ownership and reuse of the selected center field.
mod tests {
    use super::*;
    use crate::test_support::bivariate as polynomial;
    use hypersolve::IsolatedRootInterval;
    use hypersolve::bivariate_topology::{
        BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
    };
    /// Construct a rational fixture value using a nonzero integer denominator.
    fn q(n: i32, d: i32) -> Real {
        (Real::from(n) / Real::from(d)).unwrap()
    }
    /// Decompose the fixture over the supplied abscissa range and ordinates in [−1, 1].
    fn set(equation: BivariatePolynomial, first: [Real; 2]) -> PolynomialCurveSet2 {
        let topology = decompose_bivariate_curve(
            &equation,
            &BivariateCurveDomain {
                first,
                second: [(-1).into(), 1.into()],
            },
            BivariateTopologyConfig::default(),
        )
        .unwrap();
        PolynomialCurveSet2::from_topology(topology, AlgebraicFiberRootIsolationConfig::default())
            .unwrap()
    }
    /// Cut at radius 1/64 around the selected end. Verify the original equation,
    /// squared distance and reevaluation at the selected source parameter.
    fn check(curve: Curve2, equation: BivariatePolynomial) {
        let center = curve.end();
        assert!(center.coordinates().is_none());
        let radius = q(1, 64);
        let cuts = curve
            .polynomial_branch()
            .unwrap()
            .selected_circle_sections(&center, &radius, &CurveContext::STRICT)
            .unwrap();
        assert_eq!(
            cuts.len(),
            1,
            "the retained branch has exactly one chord-setback cut"
        );
        for (parameter, point) in cuts {
            assert_eq!(
                form(&point, equation.clone())
                    .unwrap()
                    .compare_to_real(&Real::zero())
                    .unwrap(),
                Ordering::Equal
            );
            let dx = form(&point, polynomial(&[&[], &[1]]))
                .unwrap()
                .subtract(&form(&center, polynomial(&[&[], &[1]])).unwrap())
                .unwrap();
            let dy = form(&point, polynomial(&[&[0, 1]]))
                .unwrap()
                .subtract(&form(&center, polynomial(&[&[0, 1]])).unwrap())
                .unwrap();
            let distance = dx
                .multiply(&dx)
                .unwrap()
                .add(&dy.multiply(&dy).unwrap())
                .unwrap();
            assert_eq!(
                distance.compare_to_real(&(&radius * &radius)).unwrap(),
                Ordering::Equal
            );
            assert_eq!(
                parameter.compare(curve.parameter_domain().start()).unwrap(),
                Ordering::Greater
            );
            assert_eq!(
                parameter.compare(curve.parameter_domain().end()).unwrap(),
                Ordering::Less
            );
            assert!(
                curve
                    .point_at(&parameter)
                    .unwrap()
                    .coincides_with(&point)
                    .unwrap()
            );
        }
    }
    #[test]
    /// Cut the selected branch at a polynomial endpoint whose coordinates remain joint.
    fn selected_circle_sections_cut_a_polynomial_endpoint_without_coordinates() {
        let equation = polynomial(&[&[0, 0, 1], &[-1]]);
        let source = set(equation.clone(), [0.into(), q(1, 4)]);
        check(source.curves()[0].clone(), equation);
    }
    #[test]
    /// Trim the cubic graph at x³ = −3/4 on the positive sheet, certify y = 1/2,
    /// then use this selected center for a chord-distance cut.
    fn selected_circle_sections_cut_an_algebraically_trimmed_elliptic_endpoint() {
        let equation = polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]);
        let source = set(equation.clone(), [(-1).into(), 0.into()]);
        let alpha: CurveParameter2 = BezierParameter2::Algebraic(
            crate::BezierAlgebraicParameter2::try_isolate(
                crate::BezierParameterPolynomial::try_new_power_basis(vec![
                    q(3, 4),
                    0.into(),
                    0.into(),
                    1.into(),
                ])
                .unwrap(),
                crate::BezierParameterInterval::try_new((-1).into(), q(-1, 2)).unwrap(),
            )
            .unwrap(),
        )
        .into();
        let restricted = source.curves()[1]
            .restrict_source(
                crate::CurveParameterRange2::try_new(Real::from(-1).into(), alpha).unwrap(),
            )
            .unwrap();
        assert_eq!(
            form(&restricted.end(), polynomial(&[&[0, 1]]))
                .unwrap()
                .compare_to_real(&q(1, 2))
                .unwrap(),
            Ordering::Equal
        );
        check(restricted, equation);
    }

    #[test]
    /// Use the positive u with u³ = 1/2 to select (u², u) on y² = x.
    /// Reject the opposite sheet and consume the selected point after reversal,
    /// similarity, restriction and definition replay.
    fn known_fiber_branch_incidence_preserves_order_reversal_similarity_and_replay() {
        let source = CurvePointDefinition2::PolynomialFiber {
            equation: polynomial(&[&[0, 0, 0, 1], &[-1]]),
            parameter: q(1, 2).into(),
            root: IsolatedRootInterval {
                lower: 0.into(),
                upper: 1.into(),
                exact_root: None,
                distinct_root_count: 1,
            },
        }
        .into_point()
        .unwrap();
        let point = CurvePointDefinition2::RationalQueryPair {
            sources: [source.clone(), source],
            numerators: [polynomial(&[&[0, 0, 1]]), polynomial(&[&[0, 1]])],
            denominators: [polynomial(&[&[1]]), polynomial(&[&[1]])],
        }
        .into_point()
        .unwrap();
        let curves = set(polynomial(&[&[0, 0, 1], &[-1]]), [0.into(), 1.into()]);
        let transform = crate::Similarity2::try_from_real_affine(
            0.into(),
            (-2).into(),
            2.into(),
            0.into(),
            1.into(),
            3.into(),
        )
        .unwrap();
        for moved in [false, true] {
            let point = if moved {
                CurvePointDefinition2::Similarity {
                    source: point.clone(),
                    transform: transform.clone(),
                }
                .into_point()
                .unwrap()
            } else {
                point.clone()
            };
            let upper = if moved {
                curves.curves()[1].transform_similarity(&transform).unwrap()
            } else {
                curves.curves()[1].clone()
            };
            let lower = if moved {
                curves.curves()[0].transform_similarity(&transform).unwrap()
            } else {
                curves.curves()[0].clone()
            };
            assert!(
                lower
                    .polynomial_branch()
                    .unwrap()
                    .point_parameter(&point, &CurveContext::STRICT)
                    .unwrap()
                    .is_none()
            );
            for curve in [upper.clone(), upper.reversed().unwrap()] {
                let parameter = curve
                    .polynomial_branch()
                    .unwrap()
                    .point_parameter(&point, &CurveContext::STRICT)
                    .unwrap()
                    .unwrap();
                assert!(
                    curve
                        .point_at(&parameter)
                        .unwrap()
                        .coincides_with(&point)
                        .unwrap()
                );
                let restricted = curve
                    .restrict_source(
                        crate::CurveParameterRange2::try_new(parameter, Real::one().into())
                            .unwrap(),
                    )
                    .unwrap();
                assert!(
                    restricted.start().coincides_with(&point).unwrap()
                        || restricted.end().coincides_with(&point).unwrap()
                );
                let replay = point.definition().unwrap().into_point().unwrap();
                let replayed_parameter = curve
                    .polynomial_branch()
                    .unwrap()
                    .point_parameter(&replay, &CurveContext::STRICT)
                    .unwrap()
                    .unwrap();
                assert!(
                    curve
                        .point_at(&replayed_parameter)
                        .unwrap()
                        .coincides_with(&point)
                        .unwrap()
                );
            }
        }
    }
    #[test]
    /// Require each chart root to retain the center coefficient field as parent,
    /// and the point at that root to reuse the root field.
    fn selected_circle_source_dependencies_remain_shared() {
        use crate::bezier_offset::{PointFormSource2, selected_field_query};
        /// Recover the selected field value for a point’s first coordinate.
        fn x_value(point: &CurvePoint2) -> crate::selected_field::Value {
            selected_field_query(
                &PointFormSource2::new(
                    point.clone(),
                    polynomial(&[&[], &[1]]),
                    polynomial(&[&[1]]),
                ),
                &CurveContext::STRICT,
            )
            .unwrap()
        }
        /// Collect extension degrees from the outermost field inward for diagnostics.
        fn degrees(field: &crate::selected_field::Field) -> Vec<usize> {
            let mut result = Vec::new();
            let mut field = field;
            while let Some(parent) = field.parent() {
                result.push(field.defining_polynomial().unwrap().len() - 1);
                field = parent;
            }
            result
        }
        let equation = polynomial(&[&[-1, 0, 1], &[], &[], &[-1]]);
        let source = set(equation, [(-1).into(), 0.into()]);
        let alpha: CurveParameter2 = BezierParameter2::Algebraic(
            crate::BezierAlgebraicParameter2::try_isolate(
                crate::BezierParameterPolynomial::try_new_power_basis(vec![
                    q(3, 4),
                    0.into(),
                    0.into(),
                    1.into(),
                ])
                .unwrap(),
                crate::BezierParameterInterval::try_new((-1).into(), q(-1, 2)).unwrap(),
            )
            .unwrap(),
        )
        .into();
        let curve = source.curves()[1]
            .restrict_source(
                crate::CurveParameterRange2::try_new(Real::from(-1).into(), alpha).unwrap(),
            )
            .unwrap();
        let branch = curve.polynomial_branch().unwrap();
        let center = curve.end();
        let center_value = x_value(&center);
        let radius = q(1, 64);
        let coefficients =
            coefficients(branch.topology().equation(), &center, &radius, true).unwrap();
        let roots = PolynomialPoint2::selected_root_candidates(
            coefficients,
            [(-1).into(), 1.into()],
            branch.source.fiber_config,
            &CurveContext::STRICT,
        )
        .unwrap()
        .unwrap();
        assert!(!roots.is_empty());
        for root in roots {
            let root_value = x_value(&root);
            let point =
                point_on_circle(&center, &radius, &root, true, &CurveContext::STRICT).unwrap();
            let point_value = x_value(&point);
            eprintln!(
                "shared circle fields: center={:?}, root={:?}, point={:?}",
                degrees(center_value.field()),
                degrees(root_value.field()),
                degrees(point_value.field())
            );
            assert!(
                root_value
                    .field()
                    .parent()
                    .unwrap()
                    .shares_authority(center_value.field())
            );
            assert!(
                point_value.field().shares_authority(root_value.field()),
                "Combining a root with its original coefficient source must reuse its selected dependencies"
            );
        }
    }
    /// A coefficient bound can interrupt the circle-chart substitution before
    /// root isolation. Preserve that cause, then recover the single upper-seam
    /// tangency with both coordinates and its source parameter intact.
    #[test]
    fn circle_chart_substitution_preserves_coefficient_refusal_and_retries() {
        use hypersolve::work_budget::{WorkKind, with_coefficient_bit_limit};
        let source = set(polynomial(&[&[-1, 2]]), [(-1).into(), 1.into()]);
        let branch = source.curves()[0].polynomial_branch().unwrap();
        let center = CurvePoint2::from(crate::Point2::new(0.into(), 0.into()));
        let radius = q(1, 2);
        let cut = || branch.selected_circle_sections(&center, &radius, &CurveContext::STRICT);
        let denied = with_coefficient_bit_limit(1, || {
            assert!(
                matches!(cut(), Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted)
            );
        });
        assert_eq!(
            denied.result.unwrap_err().kind(),
            WorkKind::CoefficientGrowth
        );
        let cuts = cut().unwrap();
        let [(parameter, point)] = cuts.as_slice() else {
            panic!("one seam contact")
        };
        assert_eq!(
            parameter.compare(&Real::zero().into()).unwrap(),
            Ordering::Equal
        );
        assert!(
            point
                .coincides_with(&crate::Point2::new(Real::zero(), radius).into())
                .unwrap()
        );
    }

    #[test]
    /// Require one upper-seam tangent for y = 1/2 in both traversal directions,
    /// before and after a rotation, translation and change of scale.
    fn selected_circle_chart_seams_own_tangent_contacts_once_through_similarity() {
        use crate::Point2;
        // The horizontal line y=1/2 touches the radius-1/2 circle at its
        // upper chart seam. Both rational charts discover the same repeated
        // endpoint root; exactly one chart owns the contact.
        let source = set(polynomial(&[&[-1, 2]]), [(-1).into(), 1.into()]);
        let transform = crate::Similarity2::try_from_real_affine(
            0.into(),
            (-2).into(),
            2.into(),
            0.into(),
            1.into(),
            3.into(),
        )
        .unwrap();
        for moved in [false, true] {
            let (curve, center, radius, expected) = if moved {
                (
                    source.curves()[0].transform_similarity(&transform).unwrap(),
                    CurvePoint2::from(Point2::new(1.into(), 3.into())),
                    Real::one(),
                    CurvePoint2::from(Point2::new(0.into(), 3.into())),
                )
            } else {
                (
                    source.curves()[0].clone(),
                    CurvePoint2::from(Point2::new(0.into(), 0.into())),
                    q(1, 2),
                    CurvePoint2::from(Point2::new(0.into(), q(1, 2))),
                )
            };
            for curve in [curve.clone(), curve.reversed().unwrap()] {
                let cuts = curve
                    .polynomial_branch()
                    .unwrap()
                    .selected_circle_sections(&center, &radius, &CurveContext::STRICT)
                    .unwrap();
                assert_eq!(cuts.len(), 1);
                let (parameter, point) = &cuts[0];
                assert_eq!(
                    parameter.compare(&Real::zero().into()).unwrap(),
                    Ordering::Equal
                );
                assert!(point.coincides_with(&expected).unwrap());
                assert!(
                    curve
                        .point_at(parameter)
                        .unwrap()
                        .coincides_with(point)
                        .unwrap()
                );
            }
        }
    }

    /// A constant chart still needs a power table and a rank-three
    /// identity. Neither refusal is an unsupported circle.
    #[test]
    fn circle_power_rows() {
        use crate::bezier_offset::refuse_matching_row;
        use crate::test_support::assert_storage_blocker;
        let t = Tensor::from_axis_polynomial(3, 2, &[Real::zero(), Real::one()]).unwrap();
        let build = || powers(&t, 0);
        assert_storage_blocker(
            refuse_matching_row::<Tensor, _>(1, 0, build),
            CurveOperation2::Evaluation,
        );
        assert_storage_blocker(
            refuse_matching_row::<usize, _>(3, 0, build),
            CurveOperation2::Evaluation,
        );
        assert_storage_blocker(powers(&t, usize::MAX), CurveOperation2::Evaluation);
        let values = powers(&t, 2).unwrap();
        assert_eq!(values.len(), 3);
        for (i, v) in values.iter().enumerate() {
            assert_eq!(v.dimensions(), &[1, 1, i + 1]);
            assert_eq!(v.coefficient(&[0, 0, i]), Some(&Real::one()));
            assert!(v.coefficients()[..i].iter().all(Real::definitely_zero));
        }
    }

    /// The cleared chart equation of 2y−1 around (0,0) at radius
    /// 1/2 is −1+2t−t². Refuse each power table, coefficient output,
    /// grid and inner row before checking the double root.
    #[test]
    fn circle_coefficient_rows() {
        use crate::storage::interrupt_workspace_for as interrupt;
        use crate::test_support::{assert_storage_blocker, check_rational_dispatch, point};
        let equation = polynomial(&[&[-1, 2]]);
        let center = point(0, 0).into();
        let radius = q(1, 2);
        let build = || coefficients(&equation, &center, &radius, false);
        for skip in 0..3 {
            assert_storage_blocker(
                interrupt::<Tensor, _>(2, skip, None, build),
                CurveOperation2::Evaluation,
            );
        }
        for denial in [
            interrupt::<CurvePointRationalForm2, _>(3, 0, None, build),
            interrupt::<Vec<Real>, _>(1, 0, None, build),
            interrupt::<Real, _>(2, 0, None, build),
        ] {
            assert_storage_blocker(denial, CurveOperation2::Evaluation);
        }
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let values = check_rational_dispatch((0, 15), || {
                crate::evaluate_under(policy.predicate_policy(), build)
            })
            .certified()
            .unwrap()
            .unwrap();
            assert_eq!(values.len(), 3);
            for (v, n) in values.iter().zip([-1, 2, -1]) {
                assert_eq!(v.compare_to_real(&n.into()).unwrap(), Ordering::Equal);
            }
        }
    }

    /// Refusing or cancelling publication of a seam contact cannot
    /// turn the tangent into an empty section. The retry owns it once.
    #[test]
    fn circle_section_contacts() {
        use crate::storage::interrupt_growth;
        use crate::test_support::{
            assert_same_point, assert_storage_blocker, check_rational_dispatch, point,
        };
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };
        let source = set(polynomial(&[&[-1, 2]]), [(-1).into(), 1.into()]);
        let branch = source.curves()[0].polynomial_branch().unwrap();
        let center = point(0, 0).into();
        let radius = q(1, 2);
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let cut = || branch.selected_circle_sections(&center, &radius, &policy);
            let interrupt =
                |token| interrupt_growth::<(CurveParameter2, CurvePoint2), _>(0, token, cut);
            assert_storage_blocker(interrupt(None), CurveOperation2::Evaluation);
            let token = CancellationToken::new();
            let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
                assert!(
                    matches!(interrupt(Some(token.clone())),Err(ExactCurveError::Blocked(b))
                  if b.operation()==CurveOperation2::Evaluation && b.reason()==UncertaintyReason::BudgetExhausted)
                );
            });
            assert_eq!(cancelled.result.unwrap_err().kind(), WorkKind::Cancellation);
            let cuts = check_rational_dispatch((2, 68), || {
                crate::evaluate_under(policy.predicate_policy(), cut)
            })
            .certified()
            .unwrap()
            .unwrap();
            let [(parameter, contact)] = cuts.as_slice() else {
                panic!("one tangency")
            };
            assert_eq!(
                parameter.compare(&Real::zero().into()).unwrap(),
                Ordering::Equal
            );
            let expected = crate::Point2::new(Real::zero(), radius.clone()).into();
            assert_same_point(contact, &expected, &policy);
            assert_same_point(
                &contact.definition().unwrap().into_point().unwrap(),
                &expected,
                &policy,
            );
        }
    }
}
