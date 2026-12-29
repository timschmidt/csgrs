//! Correlated plane points retain their selected fibers or joint query sources.

use crate::storage;
use std::cmp::Ordering;
use triomphe::Arc;

use hypersolve::{BivariatePolynomial, IsolatedRootInterval};

use crate::bezier_offset::BezierAlgebraicSelectedFiberParameter2;
use crate::{
    Aabb2, Axis2, BezierAlgebraicParameter2, BezierParameter2, BezierParameterInterval,
    BezierParameterPolynomial, Classification, CurveContext, CurveError, CurveOperation2,
    CurveParameter2, CurvePoint2, CurvePointData2, CurveResult, ExactCurveError, ExactCurveResult,
    Point2, Real, UncertaintyReason,
};

/// Coordinates retain their original selected relations and shared field authority.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PolynomialPoint2 {
    /// Unmapped coordinates and the exact construction that selected them.
    authority: PolynomialPointAuthority2,
    /// Most recent rational map, sharing its predecessors with earlier point views.
    maps: Option<Arc<PointMap>>,
}

/// One immutable map application shares its complete preceding ancestry.
struct PointMap {
    /// The map applied immediately before this one, if any.
    parent: Option<Arc<Self>>,
    /// The map taking the preceding point to this image.
    map: crate::RationalMap2,
}

impl std::fmt::Debug for PointMap {
    /// Describe this map and whether it has a predecessor without recursively printing the ancestry.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PointMap")
            .field("map", &self.map)
            .field("has_parent", &self.parent.is_some())
            .finish_non_exhaustive()
    }
}

impl PartialEq for PointMap {
    /// Compare maps from newest to oldest. A shared immutable prefix finishes the structural comparison.
    fn eq(&self, other: &Self) -> bool {
        let (mut first, mut second) = (self, other);
        loop {
            if std::ptr::eq(first, second) {
                return true;
            }
            if first.map != second.map {
                return false;
            }
            match (first.parent.as_deref(), second.parent.as_deref()) {
                (Some(a), Some(b)) => (first, second) = (a, b),
                (None, None) => return true,
                _ => return false,
            }
        }
    }
}

impl Drop for PointMap {
    /// Release uniquely owned prefixes iteratively and stop on reaching an ancestor with other owners.
    fn drop(&mut self) {
        // Releasing the last retained prefix must not recurse through every
        // ancestor. A still-shared ancestor remains owned by its other users.
        let mut parent = self.parent.take();
        while let Some(ancestor) = parent.take() {
            let Some(mut node) = Arc::into_unique(ancestor) else {
                break;
            };
            parent = node.parent.take();
        }
    }
}

/// Exact coordinate data shared by mapped and unmapped views of the point.
#[derive(Clone, Debug, PartialEq)]
enum PolynomialPointAuthority2 {
    /// A base parameter and a selected ordinate over that same base.
    Fiber {
        /// The abscissa in its original exact-scalar or isolated-parameter representation.
        base: BezierParameter2,
        /// The selected root of the specialized bivariate equation.
        fiber: BezierAlgebraicSelectedFiberParameter2,
    },
    /// Both coordinates in a common selected field with a recipe for replay.
    Queries(
        /// Shared selected coordinate pair and its defining sources.
        Arc<JointQueries2>,
    ),
}

mod joint;
mod known_fiber;
mod selected_fiber;
mod selected_root;
/// Regression checks for shared recipes, query grids and retained map owners.
#[cfg(test)]
mod storage_tests;
use joint::JointQueries2;

impl PolynomialPoint2 {
    /// Publish the immutable authority and its map prefix together.
    /// A failed owner allocation drops only this view. A stopped caller
    /// must not receive the point even if the allocation succeeded.
    fn into_point(self) -> Classification<CurvePoint2> {
        crate::policy::curve_result_with_work(|| storage::share(self))
            .map_or_else(crate::policy::projection_failure, |point| {
                Classification::Decided(CurvePoint2(CurvePointData2::Polynomial(point)))
            })
    }

    /// Return whether the unmapped point is stored as a pair of selected field values.
    pub(crate) fn has_query_authority(&self) -> bool {
        matches!(self.authority, PolynomialPointAuthority2::Queries(_))
    }

    /// Return whether the point carries at least one rational image in its ancestry.
    pub(crate) fn has_rational_maps(&self) -> bool {
        self.maps.is_some()
    }

    /// Prefix views may have different wrapper allocations while retaining the
    /// same immutable map application or selected fiber. An owning point clone
    /// keeps either key alive for the duration of one native export.
    pub(crate) fn replay_storage_key(&self) -> (u8, *const ()) {
        if let Some(map) = self.maps.as_ref() {
            (4, Arc::as_ptr(map).cast())
        } else {
            match &self.authority {
                PolynomialPointAuthority2::Fiber { fiber, .. } => {
                    (7, std::ptr::from_ref(fiber.root()).cast())
                }
                PolynomialPointAuthority2::Queries(queries) => (11, Arc::as_ptr(queries).cast()),
            }
        }
    }

    /// Classify a polynomial evaluated at this point. On a mapped native fiber,
    /// check the pulled-back denominator before using its sign to orient the numerator.
    pub(crate) fn polynomial_sign(
        &self,
        polynomial: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<hyperreal::RealSign>> {
        let PolynomialPointAuthority2::Fiber { fiber, .. } = &self.authority else {
            return crate::selected_field::finish(|| {
                let one = crate::selected_field::decided(storage::first_variable(&[Real::one()]))?;
                crate::selected_field::decided(
                    self.field_query(polynomial, &one, policy)?.sign(policy)?,
                )
            });
        };
        if self.maps.is_none() {
            return fiber.predicate_sign(polynomial, policy);
        }
        let one = decided!(storage::first_variable(&[Real::one()]), Ok);
        let (numerator, denominator) = decided!(self.pullback(polynomial, &one), Ok);
        let sign = decided!(fiber.predicate_sign(&denominator, policy)?, Ok);
        if sign == hyperreal::RealSign::Zero {
            return Err(CurveError::ZeroRationalPointDenominator);
        }
        Ok(fiber.predicate_sign(&numerator, policy)?.map(|value| {
            if sign == hyperreal::RealSign::Negative {
                match value {
                    hyperreal::RealSign::Positive => hyperreal::RealSign::Negative,
                    hyperreal::RealSign::Negative => hyperreal::RealSign::Positive,
                    value => value,
                }
            } else {
                value
            }
        }))
    }

    /// Retain the rational value over the joint or native fiber field. Pull queries
    /// through all maps and propagate a declined substitution or division.
    pub(crate) fn rational_parameter(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameter2>> {
        let PolynomialPointAuthority2::Fiber { fiber, .. } = &self.authority else {
            return self.joint_parameter(numerator, denominator, policy);
        };
        if self.maps.is_none() {
            return Ok(fiber
                .rational_image_in_retained_field(numerator, denominator, policy)?
                .map(CurveParameter2::from_selected_fiber));
        }
        let (numerator, denominator) = decided!(self.pullback(numerator, denominator), Ok);
        Ok(fiber
            .rational_image_in_retained_field(&numerator, &denominator, policy)?
            .map(CurveParameter2::from_selected_fiber))
    }

    /// Construct one point per supplied ordinate selector on a shared abscissa.
    /// For an exact abscissa, use its linear equation on the strict native fiber path.
    /// An empty selector list yields an empty point list. A refused
    /// linear equation, point list or point owner blocks construction
    /// and drops every earlier unpublished point.
    pub(crate) fn from_fiber(
        equation: BivariatePolynomial,
        base: BezierParameter2,
        roots: &[IsolatedRootInterval],
    ) -> ExactCurveResult<Vec<CurvePoint2>> {
        if roots.is_empty() {
            return Ok(Vec::new());
        }
        let policy = &CurveContext::STRICT;
        let selected = match &base {
            BezierParameter2::Algebraic(parameter) => parameter.clone(),
            BezierParameter2::Exact(value) => {
                // A linear field keeps rational slices on the same native
                // selected-fiber path. Its interval is certified, not a point
                // approximation and not a global projection of the second root.
                let coefficients = ExactCurveError::decided(
                    CurveOperation2::Construction,
                    storage::copy(&[-value.clone(), Real::one()]),
                )?;
                let polynomial = BezierParameterPolynomial::try_new_power_basis(coefficients)?;
                let interval =
                    BezierParameterInterval::try_new(value - Real::one(), value + Real::one())?;
                BezierAlgebraicParameter2::try_isolate(polynomial, interval)?
            }
        };
        let parameters = BezierAlgebraicSelectedFiberParameter2::from_checked_roots(
            equation, selected, roots, policy,
        )
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
        })?;
        let parameters = ExactCurveError::decided(CurveOperation2::Construction, parameters)?;
        let mut points = ExactCurveError::decided_for(
            CurveOperation2::Construction,
            crate::CurveFamily2::ImplicitPolynomial,
            crate::storage::workspace(parameters.len()),
        )?;
        for fiber in parameters {
            let point = Self {
                authority: PolynomialPointAuthority2::Fiber {
                    base: base.clone(),
                    fiber,
                },
                maps: None,
            };
            points.push(ExactCurveError::decided_for(
                CurveOperation2::Construction,
                crate::CurveFamily2::ImplicitPolynomial,
                point.into_point(),
            )?);
        }
        Ok(points)
    }

    /// Export only the latest map and its shared prefix, or the original
    /// joint recipe or fiber. Preserve ragged coefficient rows and propagate
    /// a refused grid before publishing a replay step.
    pub(crate) fn definition(&self) -> ExactCurveResult<crate::CurvePointDefinition2> {
        if let Some(map) = &self.maps {
            let mut source = self.clone();
            source.maps = map.parent.clone();
            return Ok(crate::CurvePointDefinition2::RationalImage {
                source: ExactCurveError::decided(CurveOperation2::Evaluation, source.into_point())?,
                map: ExactCurveError::decided(
                    CurveOperation2::Evaluation,
                    map.map.copy_definition(),
                )?,
            });
        }
        match &self.authority {
            PolynomialPointAuthority2::Fiber { base, fiber } => {
                Ok(crate::CurvePointDefinition2::PolynomialFiber {
                    equation: ExactCurveError::decided(
                        CurveOperation2::Evaluation,
                        crate::storage::copy_bivariate(fiber.defining_fiber().0),
                    )?,
                    parameter: base.clone().into(),
                    root: fiber.root().clone(),
                })
            }
            PolynomialPointAuthority2::Queries(queries) => queries.definition(),
        }
    }

    /// Append a map after the caller proves its denominator nonzero.
    /// Refusing either owner leaves the original prefix reusable.
    pub(crate) fn mapped(&self, map: crate::RationalMap2) -> Classification<CurvePoint2> {
        let node = PointMap {
            parent: self.maps.clone(),
            map,
        };
        let maps = storage::share(node)
            .map_or_else(crate::policy::projection_failure, Classification::Decided);
        Self {
            authority: self.authority.clone(),
            maps: Some(decided!(maps)),
        }
        .into_point()
    }

    /// Iterate from the outermost map toward the original point, in query pullback order.
    fn map_ancestry(&self) -> impl Iterator<Item = &crate::RationalMap2> {
        std::iter::successors(self.maps.as_deref(), |node| node.parent.as_deref())
            .map(|node| &node.map)
    }

    /// Pull a quotient back to the original coordinates, newest map first.
    /// Borrow the initial grids until a map actually substitutes them. An
    /// unsupported substitution and a refusal to retain unchanged grids
    /// are distinct failures.
    ///
    /// At common degree zero every homogeneous factor has exponent zero.
    /// Older maps then leave both constant grids unchanged once composition
    /// has put zeros in empty grids. Each map's weight was checked on entry.
    /// The caller must still check the query denominator, even if constant.
    fn pullback(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> Classification<(BivariatePolynomial, BivariatePolynomial)> {
        let mut mapped = None;
        let fixed = |p: &BivariatePolynomial| match p.coefficients.as_slice() {
            [] => true,
            [row] => matches!(row.as_slice(), [c] if !c.definitely_zero()),
            _ => false,
        };
        for map in self.map_ancestry() {
            let (n, d) = match &mapped {
                Some((n, d)) => (n, d),
                None => (numerator, denominator),
            };
            if fixed(n) && fixed(d) {
                break;
            }
            let pair = decided!(map.pullback(n, d));
            mapped = Some(pair);
        }
        Classification::Decided(match mapped {
            Some(pair) => pair,
            None => (
                decided!(crate::storage::copy_bivariate(numerator)),
                decided!(crate::storage::copy_bivariate(denominator)),
            ),
        })
    }

    /// Pair the pulled-back numerator and denominator with the corresponding unmapped point.
    pub(crate) fn source_query(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> Classification<crate::bezier_offset::PointFormSource2> {
        let (numerator, denominator) = decided!(self.pullback(numerator, denominator));
        let mut source = self.clone();
        source.maps = None;
        Classification::Decided(crate::bezier_offset::PointFormSource2::new(
            decided!(source.into_point()),
            numerator,
            denominator,
        ))
    }

    /// Return the selected coordinate as a parameter, retaining the rational query
    /// for mapped or joint points.
    pub(crate) fn coordinate_parameter(
        &self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameter2>> {
        if self.maps.is_none() && matches!(self.authority, PolynomialPointAuthority2::Fiber { .. })
        {
            return Ok(Classification::Decided(self.source_coordinate(axis)));
        }
        let polynomial = decided!(storage::coordinate_grid(axis), Ok);
        let one = decided!(storage::first_variable(&[Real::one()]), Ok);
        self.rational_parameter(&polynomial, &one, policy)
    }

    /// Extract the original abscissa or ordinate of an unmapped fiber. The caller
    /// has already dispatched joint and mapped points.
    fn source_coordinate(&self, axis: Axis2) -> CurveParameter2 {
        let PolynomialPointAuthority2::Fiber { base, fiber } = &self.authority else {
            unreachable!("native fiber coordinate")
        };
        match axis {
            Axis2::X => base.clone().into(),
            Axis2::Y => CurveParameter2::from_selected_fiber(fiber.clone()),
        }
    }

    /// Compare ax + by with the supplied value by classifying their polynomial difference.
    pub(crate) fn affine_order(
        &self,
        a: &Real,
        b: &Real,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        self.polynomial_sign(
            &decided!(storage::affine_grid(a, b, &-value.clone()), Ok),
            policy,
        )
        .map(|sign| {
            sign.map(|sign| match sign {
                hyperreal::RealSign::Negative => Ordering::Less,
                hyperreal::RealSign::Zero => Ordering::Equal,
                hyperreal::RealSign::Positive => Ordering::Greater,
            })
        })
    }

    /// Classify squared distance from the center minus the supplied squared radius.
    pub(crate) fn circle_residual_sign(
        &self,
        center: &Point2,
        radius_squared: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<hyperreal::RealSign>> {
        let two = Real::from(2);
        let constant = center.x() * center.x() + center.y() * center.y() - radius_squared;
        let grid = storage::bivariate_rows(
            [
                [constant, -(&two * center.y()), Real::one()].as_slice(),
                [-(&two * center.x())].as_slice(),
                [Real::one()].as_slice(),
            ]
            .into_iter(),
        );
        self.polynomial_sign(&decided!(grid, Ok), policy)
    }

    /// Construct ax + by + c as a parameter. Reuse a single native coordinate
    /// when a coefficient is known zero or the abscissa is exact.
    pub(crate) fn affine_parameter(
        &self,
        [a, b, c]: &[Real; 3],
        policy: &CurveContext,
    ) -> CurveResult<Classification<CurveParameter2>> {
        if self.maps.is_some() || matches!(self.authority, PolynomialPointAuthority2::Queries(_)) {
            return self.rational_parameter(
                &decided!(storage::affine_grid(a, b, c), Ok),
                &decided!(storage::first_variable(&[Real::one()]), Ok),
                policy,
            );
        }
        if a.definitely_zero() {
            if b.definitely_zero() {
                return Ok(Classification::Decided(c.clone().into()));
            }
            return self
                .source_coordinate(Axis2::Y)
                .affine_image_unbounded(b, c, policy);
        }
        if b.definitely_zero() {
            return self
                .source_coordinate(Axis2::X)
                .affine_image_unbounded(a, c, policy);
        }
        let PolynomialPointAuthority2::Fiber { base, fiber } = &self.authority else {
            unreachable!("native fiber affine form")
        };
        if let BezierParameter2::Exact(base) = base {
            return self.source_coordinate(Axis2::Y).affine_image_unbounded(
                b,
                &(a * base + c),
                policy,
            );
        }
        Ok(fiber
            .rational_image_in_retained_field(
                &decided!(storage::affine_grid(a, b, c), Ok),
                &decided!(storage::first_variable(&[Real::one()]), Ok),
                policy,
            )?
            .map(CurveParameter2::from_selected_fiber))
    }

    /// Refine the base and ordinate of a native fiber, gather one reference
    /// per map and apply the maps oldest first. A workspace refusal or work
    /// limit stops the traversal. An inconclusive image box leaves the
    /// predicate undecided. Joint points bound both coordinate queries directly.
    pub(crate) fn bounds(&self, steps: usize, policy: &CurveContext) -> Classification<Aabb2> {
        let PolynomialPointAuthority2::Fiber { base, fiber } = &self.authority else {
            return self.joint_bounds(steps, policy);
        };
        let base = decided!(
            base.clone()
                .refined_isolating_interval(steps, policy)
                .unwrap_or_else(crate::policy::projection_failure)
        );
        let (lower, upper) = match &base {
            BezierParameter2::Exact(value) => (value, value),
            BezierParameter2::Algebraic(value) => {
                (value.interval().start(), value.interval().end())
            }
        };
        let fiber = match fiber.refined(steps, policy) {
            Err(CurveError::InvalidBezierAlgebraicParameter) => {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            }
            result => decided!(CurvePoint2::point_classification(result)),
        };
        let (bottom, top) = fiber.isolating_bounds();
        let bounds = decided!(Aabb2::from_ordered_extrema(
            lower.clone(),
            bottom.clone(),
            upper.clone(),
            top.clone(),
        ));
        self.map_bounds(bounds)
    }

    /// Carry the source box through the retained maps in construction order.
    /// Preserve a resource refusal even when the caller can try another
    /// enclosure for an inconclusive denominator interval.
    fn map_bounds(&self, mut bounds: Aabb2) -> Classification<Aabb2> {
        let mut maps = Vec::new();
        for map in self.map_ancestry() {
            decided!(crate::storage::push(&mut maps, map));
        }
        for map in maps.into_iter().rev() {
            bounds = match map.bounds(&bounds) {
                Ok(image) => image,
                Err(ExactCurveError::Blocked(b)) if b.reason().is_resource_failure() => {
                    return Classification::Uncertain(b.reason());
                }
                Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
            };
        }
        Classification::Decided(bounds)
    }
}

#[cfg(test)]
mod tests {
    //! Preserve the selected fiber, denominator guards and traversal of its maps.
    use super::*;
    use crate::RationalMap2;
    use crate::test_support::{after_denial, bivariate as p, cube_root_half_point};

    /// Compare storage with full homogeneous composition, including a
    /// zero denominator and a constant paired with a nonconstant query.
    /// At x = 1/2 the first map has negative weight and sends x to −1.
    #[test]
    fn constant_pullback_preserves_grids_and_guards() {
        let one = p(&[&[1]]);
        let x = p(&[&[], &[1]]);
        let y = p(&[&[0, 1]]);
        let project = RationalMap2::new([x.clone(), y.clone()], p(&[&[-1], &[1]]));
        let step = RationalMap2::new([p(&[&[1], &[1]]), y.clone()], one.clone());
        let image = cube_root_half_point()
            .rational_image(&project)
            .unwrap()
            .rational_image(&step)
            .unwrap();
        let CurvePointData2::Polynomial(point) = &image.0 else {
            panic!("expected mapped fiber")
        };
        let root = BivariatePolynomial::new(vec![vec![r!(2).sqrt().unwrap()]]);
        for (n, d) in [
            (root, p(&[&[-2]])),
            (p(&[]), one.clone()),
            (p(&[&[0]]), one.clone()),
            (p(&[&[1, 0], &[], &[0]]), p(&[&[0]])),
            (one.clone(), x.clone()),
            (x.clone(), one.clone()),
        ] {
            let through_step = crate::test_support::decided(step.pullback(&n, &d));
            let expected =
                crate::test_support::decided(project.pullback(&through_step.0, &through_step.1));
            assert_eq!(point.pullback(&n, &d), Classification::Decided(expected));
        }
        // The translated abscissa is zero. Even x/x is undefined here.
        for weight in [p(&[&[0]]), x] {
            let pole = RationalMap2::new([weight.clone(), weight.clone()], weight);
            assert!(matches!(
                image.rational_image(&pole),
                Err(ExactCurveError::Invalid {
                    cause: CurveError::ZeroRationalPointDenominator,
                    ..
                })
            ));
        }
    }

    /// Translate then double the abscissa. Reversing this order would
    /// give 2 instead of 3. Refusing traversal storage must not publish a
    /// source box or prevent exact evaluation on retry.
    #[test]
    fn mapped_fiber_bounds_storage() {
        let map = |x| RationalMap2::new([x, p(&[&[0, 1]])], p(&[&[1]]));
        let translated = cube_root_half_point()
            .rational_image(&map(p(&[&[1], &[1]])))
            .unwrap();
        let image = translated.rational_image(&map(p(&[&[], &[2]]))).unwrap();
        let result = crate::storage::with_refused_workspace(1, 0, || image.bounds());
        assert!(matches!(result, Err(ExactCurveError::Blocked(b))
            if b.operation() == CurveOperation2::Evaluation
            && b.reason() == UncertaintyReason::StorageUnavailable));
        let bounds = image.bounds().unwrap();
        assert_eq!(bounds.min().x(), &r!(3));
        assert_eq!(bounds.max().x(), &r!(3));
        assert!(
            image
                .rational_form(p(&[&[-1, 0, 0, 2]]), p(&[&[1]]))
                .unwrap()
                .compare_to_real(&r!(0))
                .unwrap()
                .is_eq()
        );
    }

    /// A denied box proof must reach the point owner as resource
    /// exhaustion before a consumer can try a geometric fallback.
    #[test]
    fn mapped_fiber_bounds_work() {
        use hypersolve::work_budget::{
            CancellationToken, WorkBudget, WorkKind, with_cancellable_budget,
        };

        let step = RationalMap2::new([p(&[&[1], &[1]]), p(&[&[0, 1]])], p(&[&[1]]));
        let source = cube_root_half_point();
        let bounds = source.bounds().unwrap();
        let image = source.rational_image(&step).unwrap();
        let CurvePointData2::Polynomial(point) = &image.0 else {
            panic!("expected mapped fiber")
        };
        after_denial(|| {
            assert!(matches!(
                point.map_bounds(bounds.clone()),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(
                point.bounds(0, &CurveContext::STRICT),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
            assert!(matches!(image.rational_image(&step),
                Err(ExactCurveError::Blocked(b)) if b.reason() == UncertaintyReason::BudgetExhausted));
        });
        let token = CancellationToken::new();
        let report = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
            token.cancel();
            assert!(matches!(
                point.map_bounds(bounds),
                Classification::Uncertain(UncertaintyReason::BudgetExhausted)
            ));
        });
        assert_eq!(report.result.unwrap_err().kind(), WorkKind::Cancellation);
        let retry = image.rational_image(&step).unwrap();
        assert_eq!(retry.bounds().unwrap().min().x(), &r!(5 / 2));
    }
}
