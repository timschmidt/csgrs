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
    /// Copy one joint recipe without evaluating its sources or discarding
    /// guards on zero coefficients. A refused list, grid or row drops all
    /// earlier copies and leaves this selected field intact.
    pub(super) fn definition(&self) -> ExactCurveResult<crate::CurvePointDefinition2> {
        use crate::CurvePointDefinition2 as Definition;
        let copy = |grid| {
            ExactCurveError::decided(
                CurveOperation2::Evaluation,
                crate::storage::copy_bivariate(grid),
            )
        };
        Ok(match &self.definition {
            Definition::RationalQueryPair {
                sources,
                numerators,
                denominators,
            } => Definition::RationalQueryPair {
                sources: sources.clone(),
                numerators: [copy(&numerators[0])?, copy(&numerators[1])?],
                denominators: [copy(&denominators[0])?, copy(&denominators[1])?],
            },
            Definition::PolynomialFiber {
                equation,
                parameter,
                root,
            } => Definition::PolynomialFiber {
                equation: copy(equation)?,
                parameter: parameter.clone(),
                root: root.clone(),
            },
            Definition::SelectedPolynomialRoot { coefficients, root } => {
                Definition::SelectedPolynomialRoot {
                    coefficients: ExactCurveError::decided(
                        CurveOperation2::Evaluation,
                        crate::storage::collect_exact(
                            coefficients
                                .iter()
                                .map(crate::CurvePointRationalForm2::try_clone),
                        )?,
                    )?,
                    root: root.clone(),
                }
            }
            _ => unreachable!(
                "joint values originate only from query pairs, fibers and selected roots"
            ),
        })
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
    /// Copy into checked, exact-length grids so an imported query cannot
    /// retain excess capacity from its input buffers.
    #[inline(never)]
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
            let x = field::decided(sources[0].checked_copy())?;
            let y = field::decided(sources[1].checked_copy())?;
            let definition = crate::CurvePointDefinition2::RationalQueryPair {
                sources: [x.source, y.source],
                numerators: [x.numerator, y.numerator],
                denominators: [x.denominator, y.denominator],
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

/// Retain coefficient values without keeping input padding capacity.
/// A shallow move here can retain the JSON reader's spare slots for
/// every numerator and denominator in a long-lived selected point.
#[test]
fn joint_query_storage_excludes_spare_slots() {
    use crate::CurvePointDefinition2::RationalQueryPair;
    use crate::test_support::{bivariate as p, cube_root_half_point};
    let source = cube_root_half_point();
    let padded = |mut grid: BivariatePolynomial| {
        grid.coefficients.reserve(128);
        grid.coefficients[0].reserve(128);
        grid
    };
    let point = RationalQueryPair {
        sources: [source.clone(), source],
        numerators: [padded(p(&[&[0, 1]])), padded(p(&[&[0, 1]]))],
        denominators: [padded(p(&[&[1]])), padded(p(&[&[1]]))],
    }
    .into_point()
    .unwrap();
    let CurvePointData2::Polynomial(point) = point.0 else {
        panic!("joint point required");
    };
    let PolynomialPointAuthority2::Queries(queries) = &point.authority else {
        panic!("query authority required");
    };
    let RationalQueryPair {
        numerators,
        denominators,
        ..
    } = &queries.definition
    else {
        panic!("joint query pair required");
    };
    for grid in numerators.iter().chain(denominators) {
        assert_eq!(grid.coefficients.len(), 1);
        assert!(grid.coefficients.capacity() < 128);
        assert!(grid.coefficients[0].capacity() < 128);
    }
    assert_eq!(*numerators, [p(&[&[0, 1]]), p(&[&[0, 1]])]);
    assert_eq!(*denominators, [p(&[&[1]]), p(&[&[1]])]);
}
