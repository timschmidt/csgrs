//! Implicit jets and smooth-event directions in the original graph chart.

use super::*;
use hypersolve::BivariatePolynomial as Polynomial;
use hypersolve::bivariate_arithmetic::bivariate_scale as scale;

/// Failure to reserve an intermediate derivative table or coefficient row.
type GridResult<T> = Result<T, std::collections::TryReserveError>;

/// Constant denominator for evaluating a polynomial at the retained source point.
fn one() -> ExactCurveResult<Polynomial> {
    decided(storage::first_variable(&[Real::one()]))
}

/// Gradient of the topology's graph equation F(x,y) in its original chart.
struct GraphDifferential {
    /// Partial derivative with respect to the independent coordinate x.
    fx: Polynomial,
    /// Partial derivative with respect to the selected fiber coordinate y.
    fy: Polynomial,
}

impl GraphDifferential {
    /// Differentiate the graph support before any rational image is applied.
    fn new(equation: &Polynomial) -> GridResult<Self> {
        Ok(Self {
            fx: equation.partial_derivative(CurveResultantParameter::First)?,
            fy: equation.partial_derivative(CurveResultantParameter::Second)?,
        })
    }

    /// Differentiate along (Fy, −Fx). On a regular graph, dividing by Fy gives d/dx.
    fn delta(&self, p: &Polynomial) -> GridResult<Polynomial> {
        let x = self
            .fy
            .product(&p.partial_derivative(CurveResultantParameter::First)?)?;
        let y = self
            .fx
            .product(&p.partial_derivative(CurveResultantParameter::Second)?)?;
        x.difference(&y)
    }

    /// Return the numerator and squared denominator of the directional derivative of n/w.
    /// This form still applies to a smooth vertical tangent where Fy vanishes.
    fn direction(&self, n: &Polynomial, w: &Polynomial) -> GridResult<(Polynomial, Polynomial)> {
        let first = self.delta(n)?.product(w)?;
        let second = n.product(&self.delta(w)?)?;
        Ok((first.difference(&second)?, w.product(w)?))
    }
}

/// At order k >= 1 the denominator is W^(k+1) Fy^(2k-1).
/// Keeping those exponents explicit avoids repeatedly squaring the whole
/// previous denominator. No factor is cancelled from the source domain.
struct CoordinateJet {
    /// Numerator of the current derivative with respect to x.
    numerator: Polynomial,
    /// Accumulated product of the original weight and Fy powers at this order.
    denominator: Polynomial,
    /// Original rational image denominator W.
    weight: Polynomial,
    /// Derivative of W along (Fy, −Fx), shared across orders.
    delta_weight: Polynomial,
}

impl CoordinateJet {
    /// Form the first chart derivative of n/w by dividing its tangent derivative by Fy.
    fn first(n: Polynomial, w: Polynomial, d: &GraphDifferential) -> GridResult<Self> {
        let (numerator, denominator) = d.direction(&n, &w)?;
        Ok(Self {
            numerator,
            denominator: denominator.product(&d.fy)?,
            delta_weight: d.delta(&w)?,
            weight: w,
        })
    }

    /// Advance from order k to k+1 with the quotient rule, reusing δW and δFy.
    /// The two power counts must fit the integer coefficients used by this recurrence.
    fn advance(
        &mut self,
        order: usize,
        d: &GraphDifferential,
        delta_fy: &Polynomial,
    ) -> ExactCurveResult<()> {
        let k = u64::try_from(order).map_err(|_| blocked(UncertaintyReason::StorageUnavailable))?;
        let weight_power = k
            .checked_add(1)
            .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
        let fy_power = k
            .checked_mul(2)
            .and_then(|n| n.checked_sub(1))
            .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
        self.advance_powers(d, delta_fy, weight_power, fy_power)
            .map_err(row_failure)
    }

    /// Form both new polynomials before replacing the current jet. The
    /// denominator gains one W and two Fy factors per derivative.
    fn advance_powers(
        &mut self,
        d: &GraphDifferential,
        delta_fy: &Polynomial,
        weight_power: u64,
        fy_power: u64,
    ) -> GridResult<()> {
        let correction = scale(self.delta_weight.product(&d.fy)?, &Real::from(weight_power)).sum(
            &scale(self.weight.product(delta_fy)?, &Real::from(fy_power)),
        )?;
        let leading = d
            .delta(&self.numerator)?
            .product(&self.weight)?
            .product(&d.fy)?;
        let numerator = leading.difference(&self.numerator.product(&correction)?)?;
        let denominator = self
            .denominator
            .product(&self.weight)?
            .product(&d.fy.product(&d.fy)?)?;
        self.numerator = numerator;
        self.denominator = denominator;
        Ok(())
    }
}

/// Put both rational components over a common denominator and evaluate them as one
/// image of the selected point, preserving the relation between the components.
fn vector(
    point: &CurvePoint2,
    first: (&Polynomial, &Polynomial),
    second: (&Polynomial, &Polynomial),
) -> ExactCurveResult<CurveVector2> {
    let (numerators, denominator) = if first.1 == second.1 {
        (
            [
                decided(storage::copy_bivariate(first.0))?,
                decided(storage::copy_bivariate(second.0))?,
            ],
            decided(storage::copy_bivariate(first.1))?,
        )
    } else {
        (
            [
                first.0.product(second.1).map_err(row_failure)?,
                second.0.product(first.1).map_err(row_failure)?,
            ],
            first.1.product(second.1).map_err(row_failure)?,
        )
    };
    decided(CurveVector2::joint(point.rational_image(
        &crate::RationalMap2::new(numerators, denominator),
    )?))
}

impl PolynomialCurveBranch2 {
    /// Select the point in the retained parameter range. At either slab boundary use
    /// the incident event root recorded for this arc. Interior queries use the slab selector.
    fn differential_source_point(
        &self,
        value: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurvePoint2> {
        let compare = |boundary: &CurveParameter2| {
            decided(value.cmp_by_refinement(boundary, policy).map_err(invalid)?)
        };
        if compare(self.range.start())?.is_lt() || compare(self.range.end())?.is_gt() {
            return Err(invalid(CurveError::InvalidCurveParameter));
        }
        self.source_point_in_range(value, policy)
    }

    /// Return chart derivatives in ascending order at one selected point. Order zero
    /// validates the point. A positive order needs a regular x chart and coordinate
    /// maps for both image components. An unrepresentable jet produces a storage blocker.
    pub(in crate::curve) fn derivatives_at(
        &self,
        value: &CurveParameter2,
        max_order: usize,
        policy: &CurveContext,
    ) -> ExactCurveResult<Vec<CurveVector2>> {
        let mut result = Vec::new();
        result
            .try_reserve_exact(max_order)
            .map_err(|_| blocked(UncertaintyReason::StorageUnavailable))?;
        let point = self.differential_source_point(value, policy)?;
        if max_order == 0 {
            return Ok(result);
        }
        let d = GraphDifferential::new(self.topology().graph_equation()).map_err(row_failure)?;
        if point
            .rational_form(decided(storage::copy_bivariate(&d.fy))?, one()?)?
            .compare_to_real(&Real::zero())?
            .is_eq()
        {
            // The x chart is singular here. A finite limit of a particular
            // image may still exist, but requires a separate branch-limit proof.
            return Err(blocked(UncertaintyReason::Unsupported));
        }
        let (nx, wx) = decided(self.coordinate_form(0))?;
        let (ny, wy) = decided(self.coordinate_form(1))?;
        let mut x = CoordinateJet::first(nx, wx, &d).map_err(row_failure)?;
        let mut y = CoordinateJet::first(ny, wy, &d).map_err(row_failure)?;
        let delta_fy = d.delta(&d.fy).map_err(row_failure)?;
        for order in 1..=max_order {
            result.push(vector(
                &point,
                (&x.numerator, &x.denominator),
                (&y.numerator, &y.denominator),
            )?);
            if order < max_order {
                x.advance(order, &d, &delta_fy)?;
                y.advance(order, &d, &delta_fy)?;
            }
        }
        Ok(result)
    }

    /// A nonzero tangent direction oriented toward increasing source parameter.
    ///
    /// At a smooth vertical event this remains finite even though the x-chart
    /// derivative is unavailable. The sign of Fy on the certified open slab
    /// fixes the one-sided orientation. Reversal retains this parameter chart,
    /// so it does not negate the returned direction. No unit length is promised.
    ///
    /// On a smooth source, a stationary rational image uses the first
    /// nonzero derivative in a regular local parameter. Odd orders give
    /// one direction through the point. Even orders give opposite directions
    /// on either side, so only a retained endpoint selects one. An interior
    /// turn, a constant image or a singular source gradient returns
    /// [`UncertaintyReason::Unsupported`]. A direction limit can exist
    /// even where [`Curve2::derivatives_at`] returns a zero first derivative.
    ///
    /// Checked row or dimension failures block the query. The search polls
    /// shared work between orders. Its degree bound does not limit total
    /// arithmetic, coefficient growth or the storage of intermediate grids.
    pub fn tangent_direction_at(&self, value: &CurveParameter2) -> ExactCurveResult<CurveVector2> {
        let policy = crate::policy::principal_context();
        let point = self.differential_source_point(value, &policy)?;
        self.tangent_at_source(&point, value, &policy)
    }

    /// Use the selected source point already validated for this parameter.
    /// Both line section paths have this witness before mapping the contact.
    pub(super) fn tangent_at_source(
        &self,
        point: &CurvePoint2,
        value: &CurveParameter2,
        policy: &CurveContext,
    ) -> ExactCurveResult<CurveVector2> {
        let equation = self.topology().graph_equation();
        let d = GraphDifferential::new(equation).map_err(row_failure)?;
        let zero = Real::zero();
        let fy_order = point
            .rational_form(decided(storage::copy_bivariate(&d.fy))?, one()?)?
            .compare_to_real(&zero)?;
        if fy_order.is_eq()
            && point
                .rational_form(decided(storage::copy_bivariate(&d.fx))?, one()?)?
                .compare_to_real(&zero)?
                .is_eq()
        {
            return Err(blocked(UncertaintyReason::Unsupported));
        }
        let orientation = if fy_order.is_eq() {
            let sample = self.checked_slab_sample()?;
            let order = sample
                .rational_form(decided(storage::copy_bivariate(&d.fy))?, one()?)?
                .compare_to_real(&zero)?;
            if order.is_eq() {
                return Err(blocked(UncertaintyReason::Predicate));
            }
            order
        } else {
            fy_order
        };
        let sign = Real::from(if orientation.is_lt() { -1 } else { 1 });
        let (nx, wx) = decided(self.coordinate_form(0))?;
        let (ny, wy) = decided(self.coordinate_form(1))?;
        let (nx, wx) = d.direction(&nx, &wx).map_err(row_failure)?;
        let (ny, wy) = d.direction(&ny, &wy).map_err(row_failure)?;
        let mut nx = scale(nx, &sign);
        let mut ny = scale(ny, &sign);
        let direction = |x: &Polynomial, y: &Polynomial| {
            let result = vector(point, (x, &wx), (y, &wy))?;
            decided(crate::policy::decided_after_work(result))
        };
        let nonzero = |v: &CurveVector2| -> ExactCurveResult<bool> {
            let component = |axis| {
                ExactCurveError::decided(
                    CurveOperation2::Classification,
                    v.coordinate_sign_with_policy(axis, policy)?,
                )
            };
            Ok(component(crate::Axis2::X)? != RealSign::Zero
                || component(crate::Axis2::Y)? != RealSign::Zero)
        };
        let first = direction(&nx, &ny)?;
        if nonzero(&first)? {
            return Ok(first);
        }

        drop(first);

        // In the local parameter with velocity δ = (Fy, −Fx), the image
        // velocity is A/W². While all lower terms vanish, its r-th derivative
        // is δ^r(A)/W² at the point. Keep both original squared weights.
        // A nonzero restriction of A to the smooth local component has
        // vanishing order at most deg(F) deg(A) by Bézout. Other components
        // shared by F and A do not enter that local intersection number.
        let degree = |p| {
            hypersolve::bivariate_arithmetic::bivariate_active_total_degree(p)
                .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))
        };
        let limit = degree(equation)?
            .checked_mul(degree(&nx)?.max(degree(&ny)?))
            .ok_or_else(|| blocked(UncertaintyReason::StorageUnavailable))?;
        for r in 1..=limit {
            decided(crate::policy::poll_work())?;
            nx = d.delta(&nx).map_err(row_failure)?;
            ny = d.delta(&ny).map_err(row_failure)?;
            let candidate = direction(&nx, &ny)?;
            if !nonzero(&candidate)? {
                continue;
            }
            // The numerators still include sign(Fy) from the first step.
            // For odd image order r+1 this already orients the limit.
            // For even order remove that sign and approach from inside:
            // positive at the lower endpoint, negative at the upper one.
            if !r.is_multiple_of(2) {
                let at = |boundary| {
                    decided(value.cmp_by_refinement(boundary, policy).map_err(invalid)?)
                        .map(Ordering::is_eq)
                };
                let upper = at(self.range.end())?;
                if !upper && !at(self.range.start())? {
                    return Err(blocked(UncertaintyReason::Unsupported));
                }
                if upper != orientation.is_lt() {
                    let minus = Real::from(-1);
                    return direction(&scale(nx, &minus), &scale(ny, &minus));
                }
            }
            return Ok(candidate);
        }
        Err(blocked(UncertaintyReason::Unsupported))
    }
}
