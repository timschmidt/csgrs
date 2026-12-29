//! Place regular branches sharing an outgoing ray in the incoming ray's angular order.

use super::*;
use crate::bezier_tangent_order::{tangent_cross_sign, tangent_dot_sign};
use crate::classify::{classified_real_sign, sign_order};

/// A traversal start with its certified velocity and the span defining its higher contact.
pub(super) struct Branch<'a> {
    /// Stored derivatives and the selector for deferred algebraic derivatives.
    pub(super) endpoint: &'a RetainedEndpointData,
    /// Nonzero velocity oriented away from the vertex.
    pub(super) tangent: &'a RetainedTangentVector,
    /// Parameter chart from which this traversal starts.
    pub(super) fragment: &'a BezierSplitFragment2,
}

/// First nonzero derivative normal to the outgoing ray. A zero side certifies a straight germ.
struct Departure {
    /// Negative, zero or positive displacement relative to the oriented tangent.
    side: Ordering,
    /// First nonzero normal derivative order, unused for a straight branch.
    order: usize,
}

impl Departure {
    /// All normal coefficients through the support degree vanished.
    fn straight() -> Self {
        Self {
            side: Ordering::Equal,
            order: 0,
        }
    }
}

/// Resolve a directional tie. A change of angular half takes priority over the
/// within-half order, including when filled-left traversal reverses that order.
pub(super) fn compare(
    base: &RetainedTangentVector,
    first: Branch<'_>,
    second: Branch<'_>,
    filled_left: bool,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let a = decided!(first.departure(policy));
    let b = decided!(second.departure(policy));
    let local = if a.side != b.side {
        if decided!(product_sign(base, first.tangent, false, policy)) == RealSign::Zero {
            let forward = match decided!(product_sign(base, first.tangent, true, policy)) {
                RealSign::Positive => true,
                RealSign::Negative => false,
                RealSign::Zero => return Classification::Uncertain(UncertaintyReason::RealSign),
            };
            let first_half = (a.side != Ordering::Less) == forward;
            let second_half = (b.side != Ordering::Less) == forward;
            if first_half != second_half {
                return Classification::Decided(if first_half {
                    TurnOrdering::FirstBeforeSecond
                } else {
                    TurnOrdering::SecondBeforeFirst
                });
            }
        }
        a.side.cmp(&b.side)
    } else if a.side == Ordering::Equal {
        Ordering::Equal
    } else if a.order == b.order {
        if a.order > 3 {
            return Classification::Decided(TurnOrdering::SameDirection);
        }
        let comparison =
            compare_retained_same_tangent_second_order(first.endpoint, second.endpoint, policy);
        return if filled_left {
            reverse_turn_ordering(comparison)
        } else {
            comparison
        };
    } else if a.side == Ordering::Greater {
        b.order.cmp(&a.order)
    } else {
        a.order.cmp(&b.order)
    };
    Classification::Decided(match if filled_left { local.reverse() } else { local } {
        Ordering::Less => TurnOrdering::FirstBeforeSecond,
        Ordering::Greater => TurnOrdering::SecondBeforeFirst,
        Ordering::Equal => TurnOrdering::SameDirection,
    })
}

/// Sign the dot product for collinear orientation or the determinant for side.
/// Native operands stay native. Mixed operands share the represented predicate.
fn product_sign(
    a: &RetainedTangentVector,
    b: &RetainedTangentVector,
    dot: bool,
    policy: &CurveContext,
) -> Classification<RealSign> {
    if let (RetainedTangentVector::Native(a), RetainedTangentVector::Native(b)) = (a, b) {
        return classified_real_sign(
            &if dot {
                dot_vectors(a, b)
            } else {
                cross_vectors(a, b)
            },
            policy,
        );
    }
    let (a, b) = (
        decided!(Classification::from(retained_tangent_as_algebraic(a))),
        decided!(Classification::from(retained_tangent_as_algebraic(b))),
    );
    crate::policy::classification_after_work(if dot {
        tangent_dot_sign(&a, &b, policy)
    } else {
        tangent_cross_sign(&a, &b, policy)
    })
}

impl Branch<'_> {
    /// At a regular point the signed normal displacement of N/W has a numerator
    /// of degree at most the carrier degree and a locally nonzero denominator.
    /// Vanishing through that degree proves containment in the tangent line.
    fn departure(&self, policy: &CurveContext) -> Classification<Departure> {
        let (curve, parameter, reversed) = match self.fragment {
            BezierSplitFragment2::Materialized { curve, .. } => (curve, None, false),
            BezierSplitFragment2::RetainedBezier {
                source_curve,
                start,
                end,
                reversed,
                ..
            } => (
                source_curve,
                Some(if *reversed { end } else { start }),
                *reversed,
            ),
            _ => return Classification::Uncertain(UncertaintyReason::Boundary),
        };
        let degree = match curve {
            BezierSubcurve2::Quadratic(_) | BezierSubcurve2::RationalQuadratic(_) => 2,
            BezierSubcurve2::Cubic(_) => 3,
            BezierSubcurve2::Rational(curve) => curve.degree(),
        };
        for order in 2..=degree.min(3) {
            let Some(derivative) = decided!(retained_algebraic_higher_derivative(
                self.endpoint,
                order,
                policy
            )) else {
                return Classification::Uncertain(UncertaintyReason::Boundary);
            };
            if let Some(departure) = decided!(self.normal_departure(order, &derivative, policy)) {
                return Classification::Decided(departure);
            }
        }
        if let BezierSubcurve2::Rational(curve) = curve
            && degree > 3
        {
            match parameter {
                None => {
                    let RetainedTangentVector::Native(tangent) = self.tangent else {
                        return Classification::Uncertain(UncertaintyReason::Unsupported);
                    };
                    let controls = curve.homogeneous_controls();
                    return controls[0]
                        .endpoint_displacement_order(
                            (&tangent.dx, &tangent.dy),
                            controls[1..].iter(),
                            policy,
                        )
                        .map(|contact| {
                            contact.map_or(Departure::straight(), |(order, sign)| Departure {
                                order,
                                side: sign_order(sign),
                            })
                        });
                }
                Some(BezierParameter2::Algebraic(t)) => {
                    let derivatives = decided!(arrangement_projection(
                        curve.derivatives_at_algebraic_parameter(t, degree, policy),
                        UncertaintyReason::Unsupported,
                    ));
                    return self.higher_departure(
                        derivatives.iter().skip(3).map(retained_algebraic_tangent),
                        reversed,
                        policy,
                    );
                }
                Some(BezierParameter2::Exact(t)) => {
                    let derivatives =
                        decided!(curve.support_derivative_values_at(t, degree, policy));
                    return self.higher_departure(
                        derivatives.into_iter().skip(4).map(|(dx, dy)| {
                            RetainedTangentVector::native(TangentVector { dx, dy })
                        }),
                        reversed,
                        policy,
                    );
                }
            }
        }
        Classification::Decided(Departure::straight())
    }

    /// The supplied source derivatives begin at order four. Reversing the
    /// parameter flips odd derivatives while the tangent is already oriented.
    /// Stop on a refused derivative box without consulting later orders.
    fn higher_departure(
        &self,
        derivatives: impl Iterator<Item = Classification<RetainedTangentVector>>,
        reversed: bool,
        policy: &CurveContext,
    ) -> Classification<Departure> {
        for (i, derivative) in derivatives.enumerate() {
            let order = i + 4;
            let derivative = decided!(derivative);
            if let Some(mut departure) = decided!(self.normal_departure(order, &derivative, policy))
            {
                if reversed && order % 2 == 1 {
                    departure.side = departure.side.reverse();
                }
                return Classification::Decided(departure);
            }
        }
        Classification::Decided(Departure::straight())
    }

    /// Test one oriented derivative after all lower normal coefficients vanished.
    fn normal_departure(
        &self,
        order: usize,
        derivative: &RetainedTangentVector,
        policy: &CurveContext,
    ) -> Classification<Option<Departure>> {
        product_sign(self.tangent, derivative, false, policy).map(|sign| match sign {
            RealSign::Negative => Some(Departure {
                side: Ordering::Less,
                order,
            }),
            RealSign::Positive => Some(Departure {
                side: Ordering::Greater,
                order,
            }),
            RealSign::Zero => None,
        })
    }
}
