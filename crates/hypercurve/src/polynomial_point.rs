//! Correlated plane points retain their selected fibers or joint query sources.

use std::{cmp::Ordering, sync::Arc};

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
            let Some(mut node) = Arc::into_inner(ancestor) else {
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
        std::sync::Arc<JointQueries2>,
    ),
}

mod joint;
mod known_fiber;
mod selected_fiber;
mod selected_root;
use joint::JointQueries2;

impl PolynomialPoint2 {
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
            (4, std::sync::Arc::as_ptr(map).cast())
        } else {
            match &self.authority {
                PolynomialPointAuthority2::Fiber { fiber, .. } => {
                    (7, std::ptr::from_ref(fiber.root()).cast())
                }
                PolynomialPointAuthority2::Queries(queries) => {
                    (11, std::sync::Arc::as_ptr(queries).cast())
                }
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
                let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
                crate::selected_field::decided(
                    self.field_query(polynomial, &one, policy)?.sign(policy)?,
                )
            });
        };
        if self.maps.is_none() {
            return fiber.predicate_sign(polynomial, policy);
        }
        let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
        let Some((numerator, denominator)) = self.pullback(polynomial, &one) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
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
        let Some((numerator, denominator)) = self.pullback(numerator, denominator) else {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        };
        Ok(fiber
            .rational_image_in_retained_field(&numerator, &denominator, policy)?
            .map(CurveParameter2::from_selected_fiber))
    }

    /// Construct one point per supplied ordinate selector on a shared abscissa.
    /// For an exact abscissa, use its linear equation on the strict native fiber path.
    /// An empty selector list yields an empty point list.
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
                let polynomial = BezierParameterPolynomial::try_new_power_basis(vec![
                    -value.clone(),
                    Real::one(),
                ])?;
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
        Ok(parameters
            .into_iter()
            .map(|fiber| {
                CurvePoint2(CurvePointData2::Polynomial(std::sync::Arc::new(Self {
                    authority: PolynomialPointAuthority2::Fiber {
                        base: base.clone(),
                        fiber,
                    },
                    maps: None,
                })))
            })
            .collect())
    }

    /// Expose one replay step: the latest map and a shared prefix point, or the
    /// unmapped equation and selector or original joint recipe.
    pub(crate) fn definition(&self) -> crate::CurvePointDefinition2 {
        if let Some(map) = &self.maps {
            let mut source = self.clone();
            source.maps = map.parent.clone();
            return crate::CurvePointDefinition2::RationalImage {
                source: CurvePoint2(CurvePointData2::Polynomial(std::sync::Arc::new(source))),
                map: map.map.clone(),
            };
        }
        match &self.authority {
            PolynomialPointAuthority2::Fiber { base, fiber } => {
                crate::CurvePointDefinition2::PolynomialFiber {
                    equation: fiber.defining_fiber().0.clone(),
                    parameter: base.clone().into(),
                    root: fiber.root().clone(),
                }
            }
            PolynomialPointAuthority2::Queries(queries) => queries.definition(),
        }
    }

    /// Append a map to the shared ancestry. Evaluation and bounds consume it later.
    pub(crate) fn mapped(&self, map: &crate::RationalMap2) -> CurvePoint2 {
        let mut point = self.clone();
        point.maps = Some(Arc::new(PointMap {
            parent: self.maps.clone(),
            map: map.clone(),
        }));
        CurvePoint2(CurvePointData2::Polynomial(std::sync::Arc::new(point)))
    }

    /// Iterate from the outermost map toward the original point, in query pullback order.
    fn map_ancestry(&self) -> impl Iterator<Item = &crate::RationalMap2> {
        std::iter::successors(self.maps.as_deref(), |node| node.parent.as_deref())
            .map(|node| &node.map)
    }

    /// Substitute each retained map into a rational query from the image back to
    /// the original coordinates. Return no form if any substitution declines.
    fn pullback(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> Option<(BivariatePolynomial, BivariatePolynomial)> {
        let mut pair = (numerator.clone(), denominator.clone());
        for map in self.map_ancestry() {
            pair = map.pullback(&pair.0, &pair.1)?;
        }
        Some(pair)
    }

    /// Pair the pulled-back numerator and denominator with the corresponding unmapped point.
    pub(crate) fn source_query(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> Option<crate::bezier_offset::PointFormSource2> {
        let (numerator, denominator) = self.pullback(numerator, denominator)?;
        let mut source = self.clone();
        source.maps = None;
        Some(crate::bezier_offset::PointFormSource2::new(
            CurvePoint2(CurvePointData2::Polynomial(std::sync::Arc::new(source))),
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
        let polynomial = match axis {
            Axis2::X => BivariatePolynomial::new(vec![vec![Real::zero()], vec![Real::one()]]),
            Axis2::Y => BivariatePolynomial::new(vec![vec![Real::zero(), Real::one()]]),
        };
        self.rational_parameter(
            &polynomial,
            &BivariatePolynomial::new(vec![vec![Real::one()]]),
            policy,
        )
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
            &BivariatePolynomial::new(vec![vec![-value.clone(), b.clone()], vec![a.clone()]]),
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
        self.polynomial_sign(
            &BivariatePolynomial::new(vec![
                vec![
                    center.x() * center.x() + center.y() * center.y() - radius_squared,
                    -(&two * center.y()),
                    Real::one(),
                ],
                vec![-(&two * center.x())],
                vec![Real::one()],
            ]),
            policy,
        )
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
                &BivariatePolynomial::new(vec![vec![c.clone(), b.clone()], vec![a.clone()]]),
                &BivariatePolynomial::new(vec![vec![Real::one()]]),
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
                &BivariatePolynomial::new(vec![vec![c.clone(), b.clone()], vec![a.clone()]]),
                &BivariatePolynomial::new(vec![vec![Real::one()]]),
                policy,
            )?
            .map(CurveParameter2::from_selected_fiber))
    }

    /// Enclose a native point by refining its base and ordinate and mapping the box
    /// forward through its ancestry. Joint points enclose the two mapped coordinate
    /// queries directly. An undecided refinement or bound can prevent publication.
    pub(crate) fn bounds(&self, steps: usize, policy: &CurveContext) -> Classification<Aabb2> {
        let PolynomialPointAuthority2::Fiber { base, fiber } = &self.authority else {
            return self.joint_bounds(steps, policy);
        };
        let base = base.clone().refined_isolating_interval(steps, policy);
        let (lower, upper) = match &base {
            BezierParameter2::Exact(value) => (value, value),
            BezierParameter2::Algebraic(value) => {
                (value.interval().start(), value.interval().end())
            }
        };
        let fiber = match fiber.refined(steps, policy) {
            Ok(Classification::Decided(fiber)) => fiber,
            Ok(Classification::Uncertain(reason)) => return Classification::Uncertain(reason),
            Err(CurveError::InvalidBezierAlgebraicParameter) => {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            }
            Err(_) => return Classification::Uncertain(UncertaintyReason::Predicate),
        };
        let (bottom, top) = fiber.isolating_bounds();
        let mut bounds = Aabb2::new_unchecked(
            Point2::new(lower.clone(), bottom.clone()),
            Point2::new(upper.clone(), top.clone()),
        );
        for map in self.map_ancestry().collect::<Vec<_>>().into_iter().rev() {
            let Ok(image) = map.bounds(&bounds) else {
                return Classification::Uncertain(UncertaintyReason::Predicate);
            };
            bounds = image;
        }
        Classification::Decided(bounds)
    }
}
