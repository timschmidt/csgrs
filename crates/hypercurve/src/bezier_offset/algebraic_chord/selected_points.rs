//! Selected chord constructions retain exact fields and shared normalization.

use super::*;
use crate::selected_field::{self as field, Value};

/// Query x and y as coordinate polynomials over the retained point, then
/// embed them in a common selected field so later arithmetic keeps their dependence.
fn coordinates(point: &CurvePoint2, policy: &CurveContext) -> field::Result<[Value; 2]> {
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let coordinate = |polynomial| {
        selected_field_query(
            &PointFormSource2::new(point.clone(), polynomial, one.clone()),
            policy,
        )
    };
    let values = [
        coordinate(BivariatePolynomial::new(vec![
            vec![Real::zero()],
            vec![Real::one()],
        ]))?,
        coordinate(BivariatePolynomial::new(vec![vec![
            Real::zero(),
            Real::one(),
        ]]))?,
    ];
    field::joined(&values[0], &values[1], policy)
}

/// Embed a nonempty tuple into successive common fields in input order.
/// Re-embed the preceding values after each join and propagate any failed join or lift.
fn common_values(values: Vec<Value>, policy: &CurveContext) -> field::Result<Vec<Value>> {
    let mut iter = values.into_iter();
    let mut values = vec![iter.next().expect("source coordinates are nonempty")];
    for value in iter {
        let join = field::decided(values[0].field().joined_with(value.field(), policy)?)?;
        values = values
            .iter()
            .map(|value| join.embed(value))
            .collect::<Result<_, _>>()?;
        values.push(join.embed(&value)?);
    }
    Ok(values)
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
    /// Check source policy and work state before cache reuse. Only a successful strict
    /// construction of the immutable endpoint pair enters the shared cache.
    pub(crate) fn selected_field_values(&self, policy: &CurveContext) -> field::Result<[Value; 2]> {
        if !self.accepts_policy(policy) {
            return Err(field::FieldError::Uncertain(UncertaintyReason::Unsupported));
        }
        self.data
            .source
            .validate_policy(policy)
            .map_err(field::FieldError::Context)?;
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(field::FieldError::Uncertain(
                UncertaintyReason::BudgetExhausted,
            ));
        }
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
        let values = common_values(
            [start?, end?, origins[0].clone(), origins[1].clone()]
                .into_iter()
                .flatten()
                .collect(),
            policy,
        )?;
        let parent = values[0].field();
        let dx = values[2].subtract(&values[0])?;
        let dy = values[3].subtract(&values[1])?;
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
        let selected = field::decided(parent.select(
            vec![
                squared.scale(&Real::from(-1))?,
                parent.constant(Real::zero())?,
                parent.constant(Real::one())?,
            ],
            Real::zero(),
            upper,
            policy,
        )?)?;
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
        let point = |offset| -> field::Result<[Value; 2]> {
            Ok([
                selected.lift(&values[offset])?.add(&ux)?,
                selected.lift(&values[offset + 1])?.add(&uy)?,
            ])
        };
        Ok([point(4)?, point(6)?])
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

    /// Return the two selected coordinates of the support intersection. Check both
    /// source policies and work state before cache reuse. Only successful strict
    /// coordinate construction enters the immutable point cache.
    pub(crate) fn selected_field_values(&self, policy: &CurveContext) -> field::Result<[Value; 2]> {
        if !self.accepts_policy(policy) {
            return Err(field::FieldError::Uncertain(UncertaintyReason::Unsupported));
        }
        self.data
            .first
            .validate_policy(policy)
            .map_err(field::FieldError::Context)?;
        self.data
            .second
            .validate_policy(policy)
            .map_err(field::FieldError::Context)?;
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
        let _ = self.data.selected_point.set(Box::new(values));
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
        let mut endpoints = Vec::with_capacity(8);
        for line in [&self.data.first, &self.data.second] {
            for point in [line.start(), line.end()] {
                endpoints.extend(coordinates(point, policy)?);
            }
        }
        let values = common_values(endpoints, policy)?;
        let dx = values[2].subtract(&values[0])?;
        let dy = values[3].subtract(&values[1])?;
        let ex = values[6].subtract(&values[4])?;
        let ey = values[7].subtract(&values[5])?;
        let denominator = dx.multiply(&ey)?.subtract(&dy.multiply(&ex)?)?;
        if field::decided(denominator.sign(policy)?)? == RealSign::Zero {
            return Err(field::FieldError::Context(CurveError::ParallelLineSupports));
        }
        let numerator = values[4]
            .subtract(&values[0])?
            .multiply(&ey)?
            .subtract(&values[5].subtract(&values[1])?.multiply(&ex)?)?;
        let parameter = field::decided(numerator.divide(&denominator, policy)?)?;
        Ok([
            values[0].add(&dx.multiply(&parameter)?)?,
            values[1].add(&dy.multiply(&parameter)?)?,
        ])
    }
}
