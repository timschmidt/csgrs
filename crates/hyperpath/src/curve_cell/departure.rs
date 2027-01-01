//! Order branches on a common outgoing ray by their local graphs. Use the
//! same tangent frame on both sides, so parameter speed and reversal cannot
//! change the order. Only fragments with certified parallel departures enter.

use super::{
    CubicBezierRealFragment, CurveArrangementCellEdge, CurveArrangementCellEdgeKind,
    ExplicitArcArrangementFragment, QuadraticBezierRealFragment, RationalQuadraticCellFragment,
    cross, cubic_power_coefficients, homogeneous_endpoint_tangent,
    homogeneous_quadratic_power_coefficients,
};
use crate::tangent::tangent_dot;
use hyperlimit::{Point2, PredicatePolicy, compare_reals};
use hyperreal::Real;
use std::cmp::Ordering;

/// Coordinates relative to the common vertex, projected onto the outgoing
/// tangent and its left normal. With W the homogeneous weight, the local
/// graph has X = t(a + bt + ct²)/W and Y = t²(d + et)/W. The tangent test
/// has already proved the constant and linear transverse terms zero.
pub(super) struct Departure {
    /// First tangential numerator coefficient, zero at a stationary endpoint.
    a: Real,
    /// Second tangential numerator coefficient.
    b: Real,
    /// Third tangential numerator coefficient, zero for conics.
    c: Real,
    /// Second transverse numerator coefficient.
    d: Real,
    /// Third transverse numerator coefficient, zero for conics.
    e: Real,
    /// Ascending weight coefficients, with nonzero constant.
    w: [Real; 3],
}

impl Departure {
    /// Encode the common tangent line as Y = 0, including straight
    /// branches whose original parameter speed vanishes at the vertex.
    fn straight() -> Self {
        Self {
            a: Real::one(),
            b: Real::zero(),
            c: Real::zero(),
            d: Real::zero(),
            e: Real::zero(),
            w: [Real::one(), Real::zero(), Real::zero()],
        }
    }

    /// Project the oriented control differences. For a circle the signed
    /// diameter h in this frame gives X = ht/(1+t²), Y = ht²/(1+t²).
    /// A negative h uses the negative parameter side for increasing X.
    pub(super) fn new(
        axis: &Point2,
        edge: &CurveArrangementCellEdge,
        forward: bool,
        arcs: &[ExplicitArcArrangementFragment],
        quadratics: &[QuadraticBezierRealFragment],
        cubics: &[CubicBezierRealFragment],
        conics: &[RationalQuadraticCellFragment],
    ) -> Self {
        let index = edge.fragments[0];
        let delta = |from: &Point2, to: &Point2| {
            Point2::new(to.x.clone() - from.x.clone(), to.y.clone() - from.y.clone())
        };
        let quadratic = |u: Point2, v: Point2, w| {
            let a = Real::from(2) * tangent_dot(axis, &u);
            let b = tangent_dot(axis, &v) - a.clone();
            Self {
                a,
                b,
                d: cross(axis, &v),
                w,
                ..Self::straight()
            }
        };
        match edge.kind {
            CurveArrangementCellEdgeKind::Line => Self::straight(),
            CurveArrangementCellEdgeKind::ExplicitArc => {
                let arc = &arcs[index].arc;
                let from = if forward { arc.start() } else { arc.end() };
                let h = Real::from(2) * cross(axis, &delta(from, arc.center()));
                Self {
                    a: h.clone(),
                    d: h,
                    w: [Real::one(), Real::zero(), Real::one()],
                    ..Self::straight()
                }
            }
            CurveArrangementCellEdgeKind::QuadraticBezier => {
                let q = &quadratics[index].curve;
                let (from, to) = if forward {
                    (q.start(), q.end())
                } else {
                    (q.end(), q.start())
                };
                quadratic(
                    delta(from, q.control()),
                    delta(from, to),
                    Self::straight().w,
                )
            }
            CurveArrangementCellEdgeKind::RationalQuadraticBezier => {
                let q = &conics[index];
                let (from, to) = if forward {
                    (&q.start_control, &q.end_control)
                } else {
                    (&q.end_control, &q.start_control)
                };
                // The translated homogeneous differences include a factor w₀.
                let w = homogeneous_quadratic_power_coefficients(&from.w, &q.control.w, &to.w)
                    .map(|x| x * from.w.clone());
                quadratic(
                    homogeneous_endpoint_tangent(from, &q.control),
                    homogeneous_endpoint_tangent(from, to),
                    w,
                )
            }
            CurveArrangementCellEdgeKind::CubicBezier => {
                let q = &cubics[index].curve;
                let mut controls = [q.start(), q.control0(), q.control1(), q.end()];
                if !forward {
                    controls.reverse();
                }
                let [p, u, v, r] = controls;
                let [_, a, b, c] = cubic_power_coefficients(
                    &Real::zero(),
                    &tangent_dot(axis, &delta(p, u)),
                    &tangent_dot(axis, &delta(p, v)),
                    &tangent_dot(axis, &delta(p, r)),
                );
                let d = Real::from(3) * cross(axis, &delta(p, v));
                let e = cross(axis, &delta(p, r)) - d.clone();
                Self {
                    a,
                    b,
                    c,
                    d,
                    e,
                    w: Self::straight().w,
                }
            }
        }
    }

    /// A stationary departure is straight unless a cubic has a transverse
    /// third-order term. Its graph then starts at order 3/2 and lies outside
    /// every regular graph on that side. Return the sign of this term.
    fn cusp_side(&mut self, policy: PredicatePolicy) -> Option<Ordering> {
        if compare_reals(&self.a, &Real::zero(), policy).value()? != Ordering::Equal {
            return Some(Ordering::Equal);
        }
        let side = compare_reals(&self.e, &Real::zero(), policy).value()?;
        if side == Ordering::Equal {
            *self = Self::straight();
        }
        Some(side)
    }

    /// At a cusp X = b t² + c t³ and Y = e t³. Compare X as a function
    /// of |Y| by clearing denominators in b/|e|^(2/3), then c/|e|.
    /// Greater X at fixed height means a smaller height at fixed X.
    fn compare_cusps(
        &self,
        other: &Self,
        side: Ordering,
        policy: PredicatePolicy,
    ) -> Option<Ordering> {
        let leading = |p: &Self, q: &Self| {
            p.b.clone() * p.b.clone() * p.b.clone() * q.e.clone() * q.e.clone()
        };
        let order = compare_reals(&leading(self, other), &leading(other, self), policy).value()?;
        if order != Ordering::Equal {
            return Some(if side == Ordering::Less {
                order
            } else {
                order.reverse()
            });
        }
        compare_reals(
            &(other.c.clone() * self.e.clone()),
            &(self.c.clone() * other.e.clone()),
            policy,
        )
        .value()
    }

    /// Separate cusps by side and leading terms. For regular branches
    /// compare the quadratic graph coefficients (signed curvature up to
    /// a common positive scale), then successive coefficients. An
    /// undecided earlier comparison blocks every later tie-break.
    /// Distinct regular algebraic branches of degrees at most
    /// three have intersection multiplicity at most nine by Bézout's theorem.
    /// Return equality for tied local images. The scheduler orders their
    /// separate edges consistently at both ends of a shared span.
    pub(super) fn compare(mut self, mut other: Self, policy: PredicatePolicy) -> Option<Ordering> {
        let a = self.cusp_side(policy)?;
        let b = other.cusp_side(policy)?;
        if a != b {
            return Some(a.cmp(&b));
        }
        if a != Ordering::Equal {
            return self.compare_cusps(&other, a, policy);
        }
        let x = self.a.clone() * self.a.clone();
        let y = other.a.clone() * other.a.clone();
        let order = compare_reals(
            &(self.d.clone() * self.w[0].clone() * y.clone()),
            &(other.d.clone() * other.w[0].clone() * x.clone()),
            policy,
        )
        .value()?;
        if order != Ordering::Equal {
            return Some(order);
        }
        if [&self.d, &self.e, &other.d, &other.e]
            .iter()
            .all(|v| compare_reals(v, &Real::zero(), policy).value() == Some(Ordering::Equal))
        {
            return Some(Ordering::Equal);
        }
        let mut left = self.graph_remainder();
        let mut right = other.graph_remainder();
        let mut xs = x.clone();
        let mut ys = y.clone();
        for degree in 3..=9 {
            let n = 10 - degree;
            self.advance(&mut left[..=n]);
            other.advance(&mut right[..=n]);
            xs *= x.clone();
            ys *= y.clone();
            let order = compare_reals(
                &(left[0].clone() * ys.clone()),
                &(right[0].clone() * xs.clone()),
                policy,
            )
            .value()?;
            if order != Ordering::Equal {
                return Some(order);
            }
        }
        Some(Ordering::Equal)
    }

    /// Substitute t = az. Then X/a² = zB/W with B = 1+bz+acz².
    /// Expand (Y/a²)/(X/a²)² = (d+eaz)W/B² through z⁷. The constant
    /// term is the scaled quadratic graph coefficient. B(0) = 1 avoids
    /// division, and all later scale factors are positive powers of a².
    fn graph_remainder(&self) -> [Real; 8] {
        let mut values = std::array::from_fn(|_| Real::zero());
        values[0] = self.d.clone();
        values[1] = self.e.clone() * self.a.clone();
        self.multiply_weight(&mut values);
        self.divide_by_tangent(&mut values);
        self.divide_by_tangent(&mut values);
        values
    }

    /// Remove the constant and divide by X/a², exposing the next coefficient.
    /// Each step needs one fewer term of the truncated series.
    fn advance(&self, values: &mut [Real]) {
        let last = values.len() - 1;
        values.rotate_left(1);
        self.multiply_weight(&mut values[..last]);
        self.divide_by_tangent(&mut values[..last]);
    }

    /// Multiply in descending order to preserve the input coefficients.
    fn multiply_weight(&self, values: &mut [Real]) {
        let linear = self.w[1].clone() * self.a.clone();
        let quadratic = self.w[2].clone() * self.a.clone() * self.a.clone();
        for i in (0..values.len()).rev() {
            let mut v = values[i].clone() * self.w[0].clone();
            if i > 0 {
                v += values[i - 1].clone() * linear.clone();
            }
            if i > 1 {
                v += values[i - 2].clone() * quadratic.clone();
            }
            values[i] = v;
        }
    }

    /// Solve B times the output series equal to the input, from low to high.
    fn divide_by_tangent(&self, values: &mut [Real]) {
        let quadratic = self.c.clone() * self.a.clone();
        for i in 1..values.len() {
            let mut v = values[i].clone() - values[i - 1].clone() * self.b.clone();
            if i > 1 {
                v -= values[i - 2].clone() * quadratic.clone();
            }
            values[i] = v;
        }
    }
}
