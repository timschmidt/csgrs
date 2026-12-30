//! Rational plane images keep the joint source and the original pole guards.

use hypersolve::bivariate_arithmetic::{bivariate_active_total_degree, bivariate_scale};
use hypersolve::{BivariatePolynomial, CurveResultantParameter, RealInterval};

use crate::{
    Aabb2, Classification, CurveContext, CurveError, CurveFamily2, CurveOperation2, CurvePoint2,
    CurvePointData2, ExactCurveError, ExactCurveResult, Point2, Real, Similarity2,
    UncertaintyReason,
};

/// A rational map `(x(u,v)/w(u,v), y(u,v)/w(u,v))`.
///
/// This is an immutable definition, not an injectivity or nonzero-denominator
/// certificate. Applying it checks the original denominator before retaining
/// its image. Coefficients are ascending powers `[i][j] = u^i v^j`.
#[derive(Clone, Debug, PartialEq)]
pub struct RationalMap2 {
    /// Original x and y coordinate numerators over the same source variables.
    numerators: [BivariatePolynomial; 2],
    /// Original weight polynomial checked before applying the definition.
    denominator: BivariatePolynomial,
}

/// Smallest common homogeneous degree justified by the coefficient grids.
/// Skip only proved zeros. Empty grids contribute zero. Scan in place so
/// neither a term count nor a list of separate degrees needs storage.
/// A power sum that cannot fit an index blocks polynomial construction.
pub(crate) fn common_homogeneous_degree(
    polynomials: &[&BivariatePolynomial],
) -> Classification<usize> {
    let mut degree = 0;
    for polynomial in polynomials {
        let Some(active) = bivariate_active_total_degree(polynomial) else {
            return Classification::Uncertain(UncertaintyReason::StorageUnavailable);
        };
        degree = degree.max(active);
    }
    Classification::Decided(degree)
}

/// Report that a construction certificate could not be established on this input.
fn blocked() -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Construction,
        CurveFamily2::ImplicitPolynomial,
        UncertaintyReason::Unsupported,
    )
}

/// Poll the shared work scope before enclosing a box and before returning
/// either its image or the Jacobian certificate. The poll charges no units.
fn box_proof_after_work<T>(value: T) -> ExactCurveResult<T> {
    ExactCurveError::decided_for(
        CurveOperation2::Construction,
        CurveFamily2::ImplicitPolynomial,
        crate::policy::decided_after_work(value),
    )
}

/// Convert ragged rows to stored rational values without changing
/// padding. A missing normal form permits another proof. A refused
/// table or row stops the request before division.
fn rational_grid(p: &BivariatePolynomial) -> Classification<BivariatePolynomial> {
    let mut grid = decided!(crate::storage::workspace(p.coefficients.len()));
    for row in &p.coefficients {
        let mut converted = decided!(crate::storage::workspace(row.len()));
        for value in row {
            let Some(rational) = value.exact_rational_normal_form() else {
                return Classification::Uncertain(UncertaintyReason::Unsupported);
            };
            converted.push(Real::new(rational));
        }
        grid.push(converted);
    }
    Classification::Decided(BivariatePolynomial::new(grid))
}

/// A refused Jacobian table or coefficient row blocks the certificate.
fn storage_error(_: std::collections::TryReserveError) -> ExactCurveError {
    ExactCurveError::blocked(
        CurveOperation2::Construction,
        CurveFamily2::ImplicitPolynomial,
        UncertaintyReason::StorageUnavailable,
    )
}

impl RationalMap2 {
    /// Retain all three authored grids, including padding and original
    /// pole factors. Refusal drops every preceding coefficient row.
    pub(crate) fn copy_definition(&self) -> crate::Classification<Self> {
        use crate::storage::copy_bivariate;
        crate::Classification::Decided(Self::new(
            [
                decided!(copy_bivariate(&self.numerators[0])),
                decided!(copy_bivariate(&self.numerators[1])),
            ],
            decided!(copy_bivariate(&self.denominator)),
        ))
    }

    /// Retains the definition without cancelling any denominator factor.
    pub fn new(numerators: [BivariatePolynomial; 2], denominator: BivariatePolynomial) -> Self {
        Self {
            numerators,
            denominator,
        }
    }

    /// Recover the two numerator grids and the original shared denominator
    /// in constructor order, moving the coefficients without cancellation.
    /// The recipient must still check the denominator at each source point.
    pub fn into_parts(self) -> ([BivariatePolynomial; 2], BivariatePolynomial) {
        (self.numerators, self.denominator)
    }

    /// Both original coordinate numerators.
    pub const fn numerators(&self) -> &[BivariatePolynomial; 2] {
        &self.numerators
    }

    /// Original shared denominator, including removable pole factors.
    pub const fn denominator(&self) -> &BivariatePolynomial {
        &self.denominator
    }

    /// Recognize a similarity after rational affine division. The original
    /// map and its weight remain authoritative, including removable poles.
    pub(crate) fn rational_similarity(&self) -> Classification<Similarity2> {
        let [a, b, d, e, x, y] = decided!(self.rational_affine());
        match Similarity2::try_from_real_affine(a, b, d, e, x, y) {
            Ok(map) => Classification::Decided(map),
            Err(error) => crate::policy::projection_failure(error),
        }
    }

    /// Recover the coefficients of (au + bv + x, du + ev + y) by exact
    /// division over stored rational forms. A singular matrix is allowed
    /// here. Failure to recognize a quotient supplies no inverse witness.
    pub(crate) fn rational_affine(&self) -> Classification<[Real; 6]> {
        let denominator = decided!(rational_grid(&self.denominator));
        let affine = |numerator: &BivariatePolynomial| {
            let numerator = decided!(rational_grid(numerator));
            let quotient = decided!(numerator.exact_quotient(&denominator));
            for (i, row) in quotient.coefficients.iter().enumerate() {
                for (j, value) in row.iter().enumerate() {
                    if i + j > 1 && !value.definitely_zero() {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    }
                }
            }
            let coefficient = |i: usize, j: usize| {
                quotient
                    .coefficients
                    .get(i)
                    .and_then(|row| row.get(j))
                    .cloned()
                    .unwrap_or_else(Real::zero)
            };
            Classification::Decided([coefficient(1, 0), coefficient(0, 1), coefficient(0, 0)])
        };
        let [a, b, x] = decided!(affine(&self.numerators[0]));
        let [d, e, y] = decided!(affine(&self.numerators[1]));
        Classification::Decided([a, b, d, e, x, y])
    }

    /// Build (au + bv + x, du + ev + y) with unit weight. Refuse
    /// storage before returning any partially assembled definition.
    pub(crate) fn from_affine([a, b, d, e, x, y]: &[Real; 6]) -> Classification<Self> {
        use crate::storage::{affine_grid, first_variable};
        Classification::Decided(Self::new(
            [
                decided!(affine_grid(a, b, x)),
                decided!(affine_grid(d, e, y)),
            ],
            decided!(first_variable(&[Real::one()])),
        ))
    }

    /// Retain a certified similarity in a checked unit-weight chart.
    pub(crate) fn from_similarity(map: &Similarity2) -> Classification<Self> {
        let (a, b, d, e, x, y) = map.affine_components();
        Self::from_affine(&[a, b, d, e, x, y].map(Clone::clone))
    }

    /// Substitute both parts of a quotient using the larger active total
    /// degree. This preserves their relative scale. A refused power,
    /// product or accumulation row stops both substitutions. The caller
    /// retains the original denominator and point or box certificate.
    pub(crate) fn pullback(
        &self,
        numerator: &BivariatePolynomial,
        denominator: &BivariatePolynomial,
    ) -> Classification<(BivariatePolynomial, BivariatePolynomial)> {
        let degree = decided!(common_homogeneous_degree(&[numerator, denominator]));
        let compose = |p: &BivariatePolynomial| {
            p.compose_homogeneous(
                &self.numerators[0],
                &self.numerators[1],
                &self.denominator,
                degree,
            )
        };
        Classification::Decided((decided!(compose(numerator)), decided!(compose(denominator))))
    }

    /// A conservative image enclosure, after proving the denominator nonzero
    /// over the whole input box. An identically zero weight interval is invalid.
    /// An inconclusive enclosure blocks the query without proving a pole.
    /// A denied work scope blocks entry or publication. A refused
    /// corner owner reports [`UncertaintyReason::StorageUnavailable`].
    /// No subdivision is performed.
    pub fn bounds(&self, domain: &Aabb2) -> ExactCurveResult<Aabb2> {
        box_proof_after_work(())?;
        let axes = axes(domain);
        let evaluate = |p| RealInterval::evaluate_bivariate_power_basis(p, &axes[0], &axes[1]);
        let weight = evaluate(&self.denominator).ok_or_else(blocked)?;
        if weight.lower.definitely_zero() && weight.upper.definitely_zero() {
            return Err(ExactCurveError::invalid_unattributed(
                CurveOperation2::Construction,
                CurveError::ZeroRationalPointDenominator,
            ));
        }
        weight.strict_nonzero_sign().ok_or_else(blocked)?;
        let x = evaluate(&self.numerators[0])
            .and_then(|v| v.divide(&weight))
            .ok_or_else(blocked)?;
        let y = evaluate(&self.numerators[1])
            .and_then(|v| v.divide(&weight))
            .ok_or_else(blocked)?;
        ExactCurveError::decided_for(
            CurveOperation2::Construction,
            CurveFamily2::ImplicitPolynomial,
            Aabb2::from_ordered_extrema(x.lower, y.lower, x.upper, y.upper),
        )
    }

    /// Enclose a selected point after its denominator was checked at
    /// that point. A wider source box can still straddle a pole, so a
    /// geometric decline permits refinement. Resource failures stop it.
    pub(crate) fn point_bounds(&self, source: &Aabb2) -> Classification<Aabb2> {
        match self.bounds(source) {
            Ok(image) => Classification::Decided(image),
            Err(ExactCurveError::Blocked(b)) if b.reason().is_resource_failure() => {
                Classification::Uncertain(b.reason())
            }
            Err(_) => Classification::Uncertain(UncertaintyReason::Predicate),
        }
    }

    /// Carry an admitted image box into a subsequent operation. After
    /// checking the original guard, remove dependency on a common weight
    /// when both quotients are affine. Independent numerator and weight
    /// bounds can otherwise invent a pole in the next map's input box.
    /// Keep the conservative enclosure if the sharper proof declines.
    pub(crate) fn propagated_bounds(&self, domain: &Aabb2) -> ExactCurveResult<Aabb2> {
        let enclosure = self.bounds(domain)?;
        if matches!(self.denominator.coefficients.as_slice(), [row] if row.len() == 1) {
            return Ok(enclosure);
        }
        let Some([a, b, d, e, x, y]) = self.guarded_affine()? else {
            return box_proof_after_work(enclosure);
        };
        let [u, v] = axes(domain);
        let coordinate = |a, b, offset| {
            let left = RealInterval::evaluate_power_basis(&[offset, a], &u)?;
            let right = RealInterval::evaluate_power_basis(&[Real::zero(), b], &v)?;
            Some(left.add(&right))
        };
        let (Some(x), Some(y)) = (coordinate(a, b, x), coordinate(d, e, y)) else {
            return box_proof_after_work(enclosure);
        };
        ExactCurveError::decided_for(
            CurveOperation2::Construction,
            CurveFamily2::ImplicitPolynomial,
            Aabb2::from_ordered_extrema(x.lower, y.lower, x.upper, y.upper),
        )
    }

    /// Proves injectivity on a convex rectangle by strict monotonicity after
    /// a constant invertible linear change of image coordinates.
    ///
    /// The inverse homogeneous Jacobian numerator at the midpoint normalizes
    /// the map up to a positive constant factor.
    /// Exact interval bounds prove that the symmetric part of its Jacobian
    /// is positive definite everywhere. Integrating the positive quadratic
    /// form along the segment between distinct points proves distinct images.
    /// If this enclosure is inconclusive, exact division can still prove
    /// a nonsingular affine quotient. Both proofs require the original
    /// denominator guard over the entire box.
    /// A blocker means this sufficient certificate was unavailable; it does
    /// not assert noninjectivity. Strict scalar predicates govern precision.
    /// The box and orientation checks respect shared work refusals. There
    /// is no separate cap on coefficient growth or total work here.
    /// Refused Jacobian grids produce `StorageUnavailable`. Individual
    /// scalar operations may allocate separately.
    pub fn certify_injective_on(&self, domain: &Aabb2) -> ExactCurveResult<()> {
        self.certify_injective_orientation_on(domain).map(|_| ())
    }

    /// [`Self::certify_injective_on`], also returning whether the map reverses
    /// orientation on the rectangle. The certificate makes the normalized
    /// Jacobian's determinant positive throughout, so the homogeneous
    /// Jacobian's sign, a positive square multiple of the map's, is that of
    /// its exact midpoint value. The same work and storage failures as
    /// [`Self::certify_injective_on`] stop the orientation proof.
    pub fn certify_injective_orientation_on(&self, domain: &Aabb2) -> ExactCurveResult<bool> {
        self.bounds(domain)?;
        let axes = axes(domain);
        let center = axes.clone().map(|axis| {
            let mid = ((axis.lower + axis.upper) / Real::from(2)).expect("nonzero divisor");
            RealInterval {
                lower: mid.clone(),
                upper: mid,
            }
        });
        let row = |n: &BivariatePolynomial| -> Result<_, std::collections::TryReserveError> {
            let entry = |axis| {
                let left = n.partial_derivative(axis)?.product(&self.denominator)?;
                let right = n.product(&self.denominator.partial_derivative(axis)?)?;
                left.difference(&right)
            };
            Ok([
                entry(CurveResultantParameter::First)?,
                entry(CurveResultantParameter::Second)?,
            ])
        };
        let jacobian = [
            row(&self.numerators[0]).map_err(storage_error)?,
            row(&self.numerators[1]).map_err(storage_error)?,
        ];
        let mut midpoint = [[Real::zero(), Real::zero()], [Real::zero(), Real::zero()]];
        for i in 0..2 {
            for j in 0..2 {
                midpoint[i][j] = RealInterval::evaluate_bivariate_power_basis(
                    &jacobian[i][j],
                    &center[0],
                    &center[1],
                )
                .ok_or_else(blocked)?
                .lower;
            }
        }
        let determinant = &midpoint[0][0] * &midpoint[1][1] - &midpoint[0][1] * &midpoint[1][0];
        let orientation = RealInterval {
            lower: determinant.clone(),
            upper: determinant.clone(),
        }
        .strict_nonzero_sign()
        .ok_or_else(blocked)?;
        let reciprocal = (Real::one() / determinant).map_err(|_| blocked())?;
        let inverse = [
            [
                &midpoint[1][1] * &reciprocal,
                -(&midpoint[0][1] * &reciprocal),
            ],
            [
                -(&midpoint[1][0] * &reciprocal),
                &midpoint[0][0] * &reciprocal,
            ],
        ];
        // The first row borrows the original Jacobian. Its second
        // and last use can consume all four grids without another copy.
        let combine = |a: BivariatePolynomial, b: BivariatePolynomial, i: usize| {
            bivariate_scale(a, &inverse[i][0])
                .sum(&bivariate_scale(b, &inverse[i][1]))
                .map_err(storage_error)
        };
        let copy = |p| {
            ExactCurveError::decided_for(
                CurveOperation2::Construction,
                CurveFamily2::ImplicitPolynomial,
                crate::storage::copy_bivariate(p),
            )
        };
        let [[a, b], [c, d]] = jacobian;
        let xx = combine(copy(&a)?, copy(&c)?, 0)?;
        let xy = combine(copy(&b)?, copy(&d)?, 0)?;
        let yx = combine(a, c, 1)?;
        let yy = combine(b, d, 1)?;
        let off_diagonal = xy.sum(&yx).map_err(storage_error)?;
        let determinant = bivariate_scale(xx.product(&yy).map_err(storage_error)?, &Real::from(4))
            .difference(&off_diagonal.product(&off_diagonal).map_err(storage_error)?)
            .map_err(storage_error)?;
        for polynomial in [&xx, &yy, &determinant] {
            if RealInterval::evaluate_bivariate_power_basis(polynomial, &axes[0], &axes[1])
                .and_then(|interval| interval.strict_nonzero_sign())
                != Some(hyperreal::RealSign::Positive)
            {
                return self.guarded_affine_orientation();
            }
        }
        box_proof_after_work(orientation == hyperreal::RealSign::Negative)
    }

    /// Recover orientation when the interval determinant straddles
    /// zero despite an affine quotient. The caller has already proved
    /// the original weight nonzero on the entire rectangle. Only a
    /// nonzero constant determinant proves injectivity in this case.
    fn guarded_affine_orientation(&self) -> ExactCurveResult<bool> {
        box_proof_after_work(())?;
        let [a, b, d, e, _, _] = self.guarded_affine()?.ok_or_else(blocked)?;
        let determinant = (a * e - b * d)
            .exact_rational_normal_form()
            .ok_or_else(blocked)?;
        if determinant.is_zero() {
            return Err(blocked());
        }
        box_proof_after_work(determinant.is_negative())
    }

    /// After the box guard succeeds, only a non-resource decline
    /// permits continuing without an affine quotient.
    fn guarded_affine(&self) -> ExactCurveResult<Option<[Real; 6]>> {
        ExactCurveError::decided_for(
            CurveOperation2::Construction,
            CurveFamily2::ImplicitPolynomial,
            crate::policy::optional_predicate(self.rational_affine()),
        )
    }
}

/// Copy the closed horizontal and vertical bounds into the interval arithmetic kernel.
fn axes(domain: &Aabb2) -> [RealInterval; 2] {
    [
        RealInterval {
            lower: domain.min().x().clone(),
            upper: domain.max().x().clone(),
        },
        RealInterval {
            lower: domain.min().y().clone(),
            upper: domain.max().y().clone(),
        },
    ]
}

impl CurvePoint2 {
    /// Evaluate both coordinates at this point after checking the original
    /// weight. Even a removable pole remains excluded.
    ///
    /// A point with stored scalar coordinates yields a new scalar point.
    /// Selected rational-curve points, retained rational images and
    /// polynomial points keep their shared source and map for replay.
    /// Similarities and endpoints need a strict definition or resolution
    /// before applying the map. Other representations can return a typed
    /// blocker even when the weight is known to be nonzero.
    ///
    /// Refusal of a grid, coefficient row, scalar point, shared rational
    /// image or polynomial point and map owner reports [`UncertaintyReason::StorageUnavailable`].
    /// Retry with the same source and map. Scalars and other source
    /// families have separate allocation requirements.
    pub fn rational_image(&self, map: &RationalMap2) -> ExactCurveResult<Self> {
        self.rational_image_with_policy(map, &crate::policy::principal_context())
    }

    /// Check the original weight under the caller's policy, then retain the point relation
    /// or evaluate the exact scalar coordinates where available.
    pub(crate) fn rational_image_with_policy(
        &self,
        map: &RationalMap2,
        policy: &CurveContext,
    ) -> ExactCurveResult<Self> {
        if matches!(
            self.0,
            CurvePointData2::Algebraic(_) | CurvePointData2::RationalImage(_)
        ) {
            return crate::curve_point::RationalPointImage2::construct(self, map, policy);
        }
        let guard = crate::policy::resolve_certified_operation(policy, |attempt| {
            crate::curve_point::RationalPointImage2::validate_map(self, map, attempt)
        })
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
        })?;
        ExactCurveError::decided(CurveOperation2::Construction, guard.into_value())?;
        match &self.0 {
            CurvePointData2::Polynomial(point) => {
                let operation = CurveOperation2::Construction;
                let map = ExactCurveError::decided(operation, map.copy_definition())?;
                ExactCurveError::decided(operation, point.mapped(map))
            }
            CurvePointData2::Exact(point) => {
                let axes = [point.x(), point.y()].map(|value| RealInterval {
                    lower: value.clone(),
                    upper: value.clone(),
                });
                let evaluate = |p| {
                    RealInterval::evaluate_bivariate_power_basis(p, &axes[0], &axes[1])
                        .ok_or_else(blocked)
                        .map(|value| value.lower)
                };
                let weight = evaluate(&map.denominator)?;
                let coordinate = |p| {
                    (evaluate(p)? / &weight).map_err(|cause| {
                        ExactCurveError::invalid_unattributed(
                            CurveOperation2::Construction,
                            CurveError::from(cause),
                        )
                    })
                };
                let x = coordinate(&map.numerators[0])?;
                let y = coordinate(&map.numerators[1])?;
                crate::policy::curve_result_with_work(|| Point2::try_new(x, y))
                    .map(Self::from)
                    .map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
                    })
            }
            CurvePointData2::Similarity(image) => {
                let (source, transform) = image.strict_definition().ok_or_else(blocked)?;
                source
                    .rational_image_with_policy(
                        &ExactCurveError::decided(
                            CurveOperation2::Construction,
                            RationalMap2::from_similarity(transform),
                        )?,
                        policy,
                    )?
                    .rational_image_with_policy(map, policy)
            }
            CurvePointData2::Endpoint(endpoint) => {
                let source = ExactCurveError::decided(
                    CurveOperation2::Construction,
                    endpoint.resolve(&CurveContext::STRICT).map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Construction, cause)
                    })?,
                )?
                .ok_or_else(blocked)?;
                source.rational_image_with_policy(map, policy)
            }
            _ => Err(blocked()),
        }
    }
}

#[cfg(test)]
mod tests;
