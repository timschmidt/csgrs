//! Joint point values retain their source recipe and common selected field.

use super::*;
use crate::bezier_offset::PointFormSource2;
use crate::selected_field::{self as field, Value};
use std::sync::Arc;

/// Coordinates embedded in one selected field, paired with the recipe that rebuilds them.
pub(super) struct JointQueries2 {
    /// Original point queries or polynomial selector used for native replay.
    definition: crate::CurvePointDefinition2,
    /// Horizontal and vertical coordinates in the common field, in that order.
    values: [Value; 2],
}

impl std::fmt::Debug for JointQueries2 {
    /// Print the carrier name without recursively formatting shared source definitions.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // Shared operand definitions must not expand into diagnostic trees.
        f.debug_struct("JointQueries2").finish_non_exhaustive()
    }
}

impl PartialEq for JointQueries2 {
    /// Compare retained allocation identity for structural reuse. Coordinate equality requires field predicates.
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(self, other)
    }
}

impl JointQueries2 {
    /// Clone the replay recipe while retaining the shared sources on which it depends.
    pub(super) fn definition(&self) -> crate::CurvePointDefinition2 {
        self.definition.clone()
    }
}

impl PolynomialPoint2 {
    /// Store two already aligned field values and their defining recipe as an unmapped point.
    /// Callers establish the correspondence between the recipe and both coordinates.
    pub(super) fn from_joint_values(
        definition: crate::CurvePointDefinition2,
        values: [Value; 2],
    ) -> CurvePoint2 {
        CurvePoint2(CurvePointData2::Polynomial(Arc::new(Self {
            authority: PolynomialPointAuthority2::Queries(Arc::new(JointQueries2 {
                definition,
                values,
            })),
            maps: None,
        })))
    }

    /// Evaluate both guarded rational queries under strict decisions, join their fields,
    /// and retain each original source and denominator for replay.
    pub(crate) fn from_queries(
        sources: [PointFormSource2; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurvePoint2>> {
        let strict = policy.strict_counterpart();
        let policy = &strict;
        field::finish(|| {
            let first = crate::bezier_offset::selected_field_query(&sources[0], policy)?;
            let second = crate::bezier_offset::selected_field_query(&sources[1], policy)?;
            let values = field::joined(&first, &second, policy)?;
            let definition = crate::CurvePointDefinition2::RationalQueryPair {
                sources: sources.each_ref().map(|query| query.source.clone()),
                numerators: sources.each_ref().map(|query| query.numerator.clone()),
                denominators: sources.each_ref().map(|query| query.denominator.clone()),
            };
            Ok(Self::from_joint_values(definition, values))
        })
    }

    /// Pull a rational query back through the map ancestry, then evaluate it on the
    /// joint coordinates or the selected native fiber. Field division checks the denominator.
    pub(crate) fn field_query(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> field::Result<Value> {
        // A field evaluation only borrows an unmapped recipe. Ownership
        // is required separately when retaining a parameter for replay.
        let pulled;
        let inputs = if self.maps.is_none() {
            [numerator, denominator]
        } else {
            pulled = field::decided(self.pullback(numerator, denominator))?;
            [&pulled.0, &pulled.1]
        };
        let native;
        let values = match &self.authority {
            PolynomialPointAuthority2::Fiber { fiber, .. } => {
                native = crate::bezier_offset::selected_field_fiber(fiber, policy)?;
                &native
            }
            PolynomialPointAuthority2::Queries(queries) => &queries.values,
        };
        field::query(inputs, values, policy)
    }

    /// Retain the source rational form together with its selected value so subsequent
    /// scalar operations and native replay can use the same dependencies.
    pub(super) fn joint_parameter(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameter2>> {
        field::finish(|| {
            let value = self.field_query(numerator, denominator, policy)?;
            let query = PointFormSource2::new(
                CurvePoint2(CurvePointData2::Polynomial(Arc::new(self.clone()))),
                field::decided(crate::storage::copy_bivariate(numerator))?,
                field::decided(crate::storage::copy_bivariate(denominator))?,
            );
            Ok(CurveParameter2::from_polynomial_query(
                crate::selected_query_scalar::SelectedQueryScalar2::new(query, value, policy)?,
            ))
        })
    }

    /// Enclose both coordinates after applying the requested field refinements.
    /// Propagate field uncertainty; a curve error at this classification boundary yields predicate uncertainty.
    pub(super) fn joint_bounds(
        &self,
        steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        let result = field::finish(|| {
            let coordinate = |axis| match axis {
                Axis2::X => BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
                Axis2::Y => BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]),
            };
            let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
            let x = field::bounds(
                &self.field_query(&coordinate(Axis2::X), &one, policy)?,
                steps,
                policy,
            )?;
            let y = field::bounds(
                &self.field_query(&coordinate(Axis2::Y), &one, policy)?,
                steps,
                policy,
            )?;
            Ok(Aabb2::new_unchecked(
                Point2::new(x.lower, y.lower),
                Point2::new(x.upper, y.upper),
            ))
        });
        result.unwrap_or(Classification::Uncertain(UncertaintyReason::Predicate))
    }
}
