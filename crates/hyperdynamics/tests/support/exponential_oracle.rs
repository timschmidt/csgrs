//! Exact rational controls for trajectories, derivatives and numerical proposals.
use hyperreal::Rational as Q;

/// Bracket exp(t) by its degree-d partial sum and a geometric tail.
/// Require 0 ≤ t < d + 2. After the first omitted term, successive
/// terms have ratio at most t/(d + 2), strictly below one. At t = 0
/// the first omitted term vanishes and both bounds are exactly one.
pub fn exp_bounds(t: &Q, degree: u16) -> (Q, Q) {
    let d = i32::from(degree);
    assert!(t >= &Q::zero() && t < &Q::from(d + 2));
    let mut term = Q::one();
    let mut lower = term.clone();
    for k in 1..=d {
        term = &term * t / Q::from(k);
        lower = lower + &term;
    }
    let omitted = term * t / Q::from(d + 1);
    let upper = &lower + omitted / (Q::one() - t / Q::from(d + 2));
    (lower, upper)
}
