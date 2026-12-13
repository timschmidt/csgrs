//! Strict angular charts for spatial directions and periodic surface coordinates.

use super::{GeometryResult, Ordering, Real, compare_reals, decided_order};

/// Determines whether two angles a full turn apart represent the same output.
pub(crate) enum AngleChart {
    /// Single-valued angle in (-π, π], with zero at the origin by convention.
    Principal,
    /// A representative modulo 2π. The receiving trim selects its own periodic lift.
    Periodic,
}

impl AngleChart {
    /// Prefer the usual principal representative whenever its quadrant is known.
    /// On the right half-plane, `atan(y/x)` includes y = 0. For y > 0 or
    /// y < 0, sign(y)·π/2 − atan(x/y) is continuous across x = 0.
    /// If x < 0 and the sign of y is unresolved, only a periodic caller
    /// can use π + atan(y/x). Preserve the strict receipt for an undecidable
    /// required sign and propagate failures of the checked scalar operations.
    pub(crate) fn atan2(self, y: Real, x: Real) -> GeometryResult<Real> {
        use Ordering::{Equal, Greater, Less};
        let zero = Real::zero();
        let y_order = decided_order(compare_reals(&y, &zero, crate::STRICT_PREDICATES));
        let x_order = decided_order(compare_reals(&x, &zero, crate::STRICT_PREDICATES));
        match (y_order, x_order) {
            (Ok(Equal), Ok(Equal | Greater)) => Ok(zero),
            (Ok(Equal), Ok(Less)) => Ok(Real::pi()),
            (Ok(side @ (Greater | Less)), x_order @ (Ok(Equal) | Err(_))) => {
                let signed_pi = if side == Greater {
                    Real::pi()
                } else {
                    -Real::pi()
                };
                let half_pi = (signed_pi / Real::from(2))?;
                if x_order.is_ok() {
                    Ok(half_pi)
                } else {
                    Ok(half_pi - (x / y)?.atan()?)
                }
            }
            (_, Ok(Greater)) => Ok((y / x)?.atan()?),
            (Ok(Less), Ok(Less)) => Ok((y / x)?.atan()? - Real::pi()),
            (Ok(Greater), Ok(Less)) => Ok((y / x)?.atan()? + Real::pi()),
            (Err(_), Ok(Less)) if matches!(self, Self::Periodic) => {
                Ok(Real::pi() + (y / x)?.atan()?)
            }
            (Err(reason), _) | (_, Err(reason)) => Err(reason),
        }
    }
}

#[cfg(test)]
/// Principal branch decisions when just one coordinate can be ordered.
mod tests {
    use super::*;

    /// Preserve the sign refusal at the principal cut and choose the analytic
    /// expression in each continuous half-plane.
    #[test]
    fn principal_half_planes_preserve_displacement_and_required_refusals() {
        let tiny: Real = "1e-2000".parse().unwrap();
        let gap = (Real::pi() + &tiny + &tiny).exp().unwrap() - (Real::pi() + tiny).exp().unwrap();
        let refusal = decided_order(compare_reals(&gap, &Real::zero(), crate::STRICT_PREDICATES))
            .unwrap_err();
        for x in [Real::zero(), -Real::one()] {
            assert_eq!(
                AngleChart::Principal.atan2(gap.clone(), x).unwrap_err(),
                refusal
            );
        }
        assert_eq!(
            AngleChart::Principal
                .atan2(Real::zero(), gap.clone())
                .unwrap_err(),
            refusal
        );
        assert_eq!(
            AngleChart::Periodic
                .atan2(gap.clone(), gap.clone())
                .unwrap_err(),
            refusal
        );
        let a = AngleChart::Principal
            .atan2(gap.clone(), Real::one())
            .unwrap();
        let upper = AngleChart::Principal
            .atan2(Real::one(), gap.clone())
            .unwrap();
        let lower = AngleChart::Principal
            .atan2(-Real::one(), gap.clone())
            .unwrap();
        let half_pi = (Real::pi() / Real::from(2)).unwrap();
        // Each displacement has magnitude atan(gap). For 0 < gap < 1,
        // integrating 1/(1+t²) puts it strictly between gap/2 and gap.
        // The looser upper bound avoids resolving a difference of cubic order.
        let lower_bound = (&gap / Real::from(2)).unwrap();
        let upper_bound = gap * Real::from(2);
        for displacement in [a, &half_pi - upper, lower + half_pi] {
            assert_eq!(
                (&displacement - &lower_bound).refine_sign_until(-8192),
                Some(hyperreal::RealSign::Positive)
            );
            assert_eq!(
                (&upper_bound - displacement).refine_sign_until(-8192),
                Some(hyperreal::RealSign::Positive)
            );
        }
    }
}
