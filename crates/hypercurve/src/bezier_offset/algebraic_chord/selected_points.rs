//! Selected chord constructions retain exact fields and shared normalization.

use super::*;
use crate::selected_field::{self as field, Value};

/// Query x and y as coordinate polynomials over the retained point, then
/// embed them in a common selected field so later arithmetic keeps their dependence.
fn coordinates(point: &CurvePoint2, policy: &CurveContext) -> field::Result<[Value; 2]> {
    let unit = [Real::one()];
    let coordinate = |polynomial| {
        let one = field::decided(crate::storage::first_variable(&unit))?;
        selected_field_query(
            &PointFormSource2::new(point.clone(), polynomial, one),
            policy,
        )
    };
    let values = [
        coordinate(field::decided(crate::storage::first_variable(&[
            Real::zero(),
            Real::one(),
        ]))?)?,
        coordinate(field::decided(crate::storage::bivariate_rows(
            std::iter::once([Real::zero(), Real::one()].as_slice()),
        ))?)?,
    ];
    field::joined(&values[0], &values[1], policy)
}

/// Align the four ordered pairs without allocating intermediate
/// coordinate rows. Each new coordinate joins the preceding field,
/// then the entire prefix is embedded in order. Discard failed joins.
fn common_values(
    mut pairs: [[Value; 2]; 4],
    policy: &CurveContext,
) -> field::Result<[[Value; 2]; 4]> {
    let row = pairs.as_flattened_mut();
    for end in 2..=row.len() {
        field::join_last(&mut row[..end], policy)?;
    }
    Ok(pairs)
}

impl BezierAlgebraicChordParallelPoint2 {
    /// Cache whether an explicit origin or either chord endpoint retains a joint field.
    pub(crate) fn uses_selected_field(&self) -> bool {
        // Without an explicit origin the source endpoint is one of the source
        // chord's endpoints, so the answer is shared by the whole pair.
        *self.data.joint_field.get_or_init(|| {
            self.data
                .source_point
                .as_deref()
                .into_iter()
                .chain([self.data.source.start(), self.data.source.end()])
                .any(point_retains_joint_field)
        })
    }

    /// Return the chosen translated or displaced endpoint in selected-field coordinates.
    /// Consume the displacement, chord and origin evidence before cache reuse. Only a successful strict
    /// construction of the immutable endpoint pair enters the shared cache.
    pub(crate) fn selected_field_values(&self, policy: &CurveContext) -> field::Result<[Value; 2]> {
        field::decided(self.consume_policy(policy))?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(field::FieldError::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        field::curve(self.source_endpoint().validate_image(policy))?;
        if let Some(values) = self.data.selected_points.get() {
            return Ok(values[usize::from(self.at_end)].clone());
        }
        let values = policy.strict_predicate_pass(|| self.build_selected_points(policy))?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(field::FieldError::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        // Immutable source, direction, origin, distance and policy own this
        // derived pair. Every racing reader uses the retained winner. Failed
        // attempts never become capability evidence or poison larger retries.
        let _ = self.data.selected_points.set(values);
        Ok(self
            .data
            .selected_points
            .get()
            .expect("successful selected point import is retained")[usize::from(self.at_end)]
        .clone())
    }

    /// Translate both origins directly at structurally zero distance. Otherwise join the
    /// origins with the direction endpoints, select the positive square root of the
    /// squared chord length, and scale the tangent or left normal by signed distance.
    /// A nonpositive squared direction cannot supply a unit displacement.
    fn build_selected_points(&self, policy: &CurveContext) -> field::Result<[[Value; 2]; 2]> {
        let origins = match self.data.source_point.as_deref() {
            Some(origin) => [origin, origin],
            None => [self.data.source.start(), self.data.source.end()],
        };
        let [first, second] = origins.map(|point| coordinates(point, policy));
        let origins = [first?, second?];
        let displacement = [&self.data.translation_x, &self.data.translation_y];
        if self.data.distance.definitely_zero() {
            let translate = |origin: &[Value; 2]| -> field::Result<[Value; 2]> {
                Ok([
                    origin[0].add(&origin[0].field().constant(displacement[0].clone())?)?,
                    origin[1].add(&origin[1].field().constant(displacement[1].clone())?)?,
                ])
            };
            return Ok([translate(&origins[0])?, translate(&origins[1])?]);
        }
        let [start, end] = self
            .source_direction_endpoints(policy)
            .map(|point| coordinates(point, policy));
        let [first, second] = origins;
        let [start, end, first, second] = common_values([start?, end?, first, second], policy)?;
        let parent = start[0].field();
        let dx = end[0].subtract(&start[0])?;
        let dy = end[1].subtract(&start[1])?;
        let squared = dx.multiply(&dx)?.add(&dy.multiply(&dy)?)?;
        if field::decided(squared.sign(policy)?)? != RealSign::Positive {
            return Err(field::FieldError::Context(CurveError::Topology(
                "a selected chord displacement lost its nonzero direction".into(),
            )));
        }
        // The exact positive radicand has an upper bound u>0; u+1 is a
        // strict upper bound for sqrt(u). This original quadratic and its
        // positive open selector remain the shared speed's authority.
        let upper = field::decided(squared.enclosed(policy)?)?
            .interval()
            .upper
            .clone()
            + Real::one();
        let mut equation = field::decided(crate::storage::workspace(3))?;
        equation.push(squared.scale(&Real::from(-1))?);
        equation.push(parent.constant(Real::zero())?);
        equation.push(parent.constant(Real::one())?);
        let selected = field::decided(parent.select(equation, Real::zero(), upper, policy)?)?;
        let speed = selected.generator()?;
        let factor = field::decided(
            selected
                .constant(self.data.distance.clone())?
                .divide(&speed, policy)?,
        )?;
        let (ux, uy) = match self.data.direction {
            BezierAlgebraicChordUnitDisplacement2::Tangent => (dx, dy),
            BezierAlgebraicChordUnitDisplacement2::LeftNormal => (dy.scale(&Real::from(-1))?, dx),
        };
        let ux = selected
            .lift(&ux)?
            .multiply(&factor)?
            .add(&selected.constant(displacement[0].clone())?)?;
        let uy = selected
            .lift(&uy)?
            .multiply(&factor)?
            .add(&selected.constant(displacement[1].clone())?)?;
        let point = |origin: &[Value; 2]| -> field::Result<[Value; 2]> {
            Ok([
                selected.lift(&origin[0])?.add(&ux)?,
                selected.lift(&origin[1])?.add(&uy)?,
            ])
        };
        Ok([point(&first)?, point(&second)?])
    }
}

impl BezierAlgebraicChordPairPoint2 {
    /// Cache whether any of the four defining endpoints retains a joint field.
    pub(crate) fn uses_selected_field(&self) -> bool {
        *self.data.selected_field_hint.get_or_init(|| {
            [&self.data.first, &self.data.second]
                .into_iter()
                .flat_map(|line| [line.start(), line.end()])
                .any(point_retains_joint_field)
        })
    }

    /// Return the two selected coordinates of the support intersection. Consume the point and both
    /// support policies before returning a fresh or cached value. Only successful strict
    /// coordinate construction enters the immutable point cache. Refusing
    /// a coordinate grid or the final pair owner leaves the cache retryable.
    pub(crate) fn selected_field_values(&self, policy: &CurveContext) -> field::Result<[Value; 2]> {
        field::decided(self.consume_policy(policy))?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(field::FieldError::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        if let Some(values) = self.data.selected_point.get() {
            return Ok((**values).clone());
        }
        let values = policy.strict_predicate_pass(|| self.build_selected_point(policy))?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(field::FieldError::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
        // These exact values depend only on the immutable four source points
        // and their nonparallel supports. Failed joins/proofs are never cached.
        let owner = field::decided(crate::policy::classification_after_work(
            crate::storage::boxed(values),
        ))?;
        let _ = self.data.selected_point.set(owner);
        Ok((**self
            .data
            .selected_point
            .get()
            .expect("a successful selected point is retained"))
        .clone())
    }

    /// Intersect the two supporting lines in one common endpoint field. The
    /// determinant gives the first line parameter. A zero denominator reports
    /// parallel supports. This computation imposes no segment parameter bounds.
    fn build_selected_point(&self, policy: &CurveContext) -> field::Result<[Value; 2]> {
        let [a, b, c, d] = common_values(
            [
                coordinates(self.data.first.start(), policy)?,
                coordinates(self.data.first.end(), policy)?,
                coordinates(self.data.second.start(), policy)?,
                coordinates(self.data.second.end(), policy)?,
            ],
            policy,
        )?;
        let dx = b[0].subtract(&a[0])?;
        let dy = b[1].subtract(&a[1])?;
        let ex = d[0].subtract(&c[0])?;
        let ey = d[1].subtract(&c[1])?;
        let denominator = dx.multiply(&ey)?.subtract(&dy.multiply(&ex)?)?;
        if field::decided(denominator.sign(policy)?)? == RealSign::Zero {
            return Err(field::FieldError::Context(CurveError::ParallelLineSupports));
        }
        let numerator = c[0]
            .subtract(&a[0])?
            .multiply(&ey)?
            .subtract(&c[1].subtract(&a[1])?.multiply(&ex)?)?;
        let parameter = field::decided(numerator.divide(&denominator, policy)?)?;
        Ok([
            a[0].add(&dx.multiply(&parameter)?)?,
            a[1].add(&dy.multiply(&parameter)?)?,
        ])
    }
}

/// A left unit displacement along (3,4) uses the positive root of
/// s²−25. A refused speed equation must leave both endpoints uncached.
/// An exhausted caller cannot publish the warm pair either.
#[test]
fn selected_chord_speed_row() {
    use crate::test_support::{after_denial, check_rational_dispatch, displaced_point, point};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let make = || {
            let CurvePointData2::AlgebraicChordParallel(value) =
                displaced_point(&point(2, 3), &policy).0
            else {
                unreachable!()
            };
            value
        };
        let value = make();
        let run = || value.selected_field_values(&policy);
        assert!(matches!(
            crate::storage::refuse_workspace_for::<Value, _>(3, run),
            Err(field::FieldError::Uncertain(
                UncertaintyReason::StorageUnavailable
            ))
        ));
        assert!(value.data.selected_points.get().is_none());
        let check = |values: [Value; 2]| {
            for (v, n) in values.iter().zip([2, 3]) {
                let error = v.subtract(&v.field().constant(n.into()).unwrap()).unwrap();
                assert_eq!(
                    field::decided(error.sign(&policy).unwrap()).unwrap(),
                    RealSign::Zero
                );
            }
        };
        check(run().unwrap());
        assert!(value.data.selected_points.get().is_some());
        after_denial(|| {
            assert!(matches!(
                run(),
                Err(field::FieldError::Uncertain(
                    UncertaintyReason::BudgetExhausted
                ))
            ))
        });
        check(run().unwrap());
        check(
            check_rational_dispatch((14, 48), || {
                crate::evaluate_under(policy.predicate_policy(), || {
                    make().selected_field_values(&policy)
                })
            })
            .certified()
            .unwrap()
            .unwrap(),
        );
    }
}

/// Intersect y = x with y = 2−x. Neither a refused coordinate grid
/// nor a refused owner of the completed point may publish a cache hit.
#[test]
fn selected_chord_intersection_owner() {
    use crate::classify::LineSide::{Left, Right};
    use crate::test_support::{after_denial, decided_ok, point};
    for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
        let chord = |a: Point2, b: Point2| {
            decided_ok(BezierAlgebraicChord2::try_new(a.into(), b.into(), &policy))
        };
        let pair = BezierAlgebraicChordPairPoint2::new(
            chord(point(0, 0), point(3, 3)),
            chord(point(0, 2), point(3, -1)),
            [Right, Left],
            [Left, Right],
            RealSign::Negative,
            &policy,
        );
        let run = || pair.selected_field_values(&policy);
        for attempt in [
            crate::storage::refuse_workspace_for::<Vec<Real>, _>(2, run),
            crate::storage::refuse_workspace_for::<Real, _>(2, run),
            crate::storage::refuse_box_for::<[Value; 2], _>(run),
        ] {
            assert!(
                matches!(
                    attempt,
                    Err(field::FieldError::Uncertain(
                        UncertaintyReason::StorageUnavailable
                    ))
                ),
                "{attempt:?}"
            );
        }
        assert!(pair.data.selected_point.get().is_none());
        for _ in 0..2 {
            after_denial(|| {
                assert!(matches!(
                    run(),
                    Err(field::FieldError::Uncertain(
                        UncertaintyReason::BudgetExhausted
                    ))
                ))
            });
            for coordinate in run().unwrap() {
                let one = coordinate.field().constant(Real::one()).unwrap();
                let delta = coordinate.subtract(&one).unwrap();
                assert_eq!(
                    field::decided(delta.sign(&policy).unwrap()).unwrap(),
                    RealSign::Zero
                );
            }
            assert!(pair.data.selected_point.get().is_some());
        }
    }
}
