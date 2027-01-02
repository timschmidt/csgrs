//! Exact coordinate units and the domain evidence carried by angular coordinates.

use crate::{Context, Error, Receipt, Result};
use hyperreal::Real;
use std::{cmp::Ordering, sync::Arc};

/// An exact represented angle, stored in radians without implicit wrapping.
#[derive(Clone, Debug, PartialEq)]
pub struct Angle(
    /// Represented radian value, including any unrolled turns.
    Real,
);

impl Angle {
    /// Constructs an angle in radians.
    pub fn radians(value: Real) -> Self {
        Self(value)
    }
    /// Constructs an angle in degrees with an exact symbolic conversion.
    pub fn degrees(value: Real) -> Self {
        Self(value.to_radians())
    }
    /// Borrows the represented radian value.
    pub fn as_radians(&self) -> &Real {
        &self.0
    }
    /// Returns the represented degree value using exact scalar arithmetic.
    pub fn as_degrees(&self) -> Real {
        self.0.to_degrees()
    }
}

/// An exact represented length, stored in metres; signed heights are permitted.
#[derive(Clone, Debug, PartialEq)]
pub struct Length(
    /// Signed length in metres, including negative ellipsoidal heights.
    Real,
);

impl Length {
    /// Constructs a length in metres.
    pub fn metres(value: Real) -> Self {
        Self(value)
    }
    /// Constructs a length in kilometres with an exact scale conversion.
    pub fn kilometres(value: Real) -> Self {
        Self(value * Real::from(1000))
    }
    /// Borrows the represented value in metres.
    pub fn as_metres(&self) -> &Real {
        &self.0
    }
}

/// Geodetic latitude in the closed interval [-pi/2, pi/2].
#[derive(Clone, Debug)]
pub struct Latitude {
    /// Represented surface-normal latitude in radians.
    angle: Angle,
    /// Domain validation or construction history inherited by positions.
    receipt: Receipt,
    /// Isometric latitude and polar/equatorial axis ratio of a native inverse.
    /// Their defining relation proves the returned angle lies strictly between the poles.
    isometric: Option<(Real, Real)>,
    /// Finite tangent whose principal arctangent establishes an open-domain latitude.
    atan_tangent: Option<Real>,
}

impl Latitude {
    /// Invert a finite isometric latitude on the surface with the given positive axis ratio.
    /// Retain both operands so projection on the same surface ratio can recover the original value.
    pub(crate) fn inverse_isometric(
        psi: Real,
        axis_ratio: Real,
        parent: Receipt,
        context: &mut Context,
    ) -> Result<Self> {
        context.checkpoint()?;
        let angle = Angle::radians(psi.clone().inverse_isometric_latitude(&axis_ratio)?);
        let receipt = context.receipt(
            "inverse isometric latitude: open domain",
            vec![parent],
            Vec::new(),
            None,
        )?;
        Ok(Self {
            angle,
            receipt,
            isometric: Some((psi, axis_ratio)),
            atan_tangent: None,
        })
    }

    /// Form the principal arctangent and retain the finite tangent as evidence that this latitude is interior.
    pub(crate) fn from_tangent(
        tangent: Real,
        parent: Receipt,
        context: &mut Context,
    ) -> Result<Self> {
        context.checkpoint()?;
        let angle = Angle::radians(tangent.clone().atan()?);
        let receipt = context.receipt(
            "latitude from finite tangent: open domain",
            vec![parent],
            Vec::new(),
            None,
        )?;
        Ok(Self {
            angle,
            receipt,
            isometric: None,
            atan_tangent: Some(tangent),
        })
    }

    /// Report whether the construction itself certifies strict exclusion of both poles.
    pub(crate) fn has_open_domain(&self) -> bool {
        self.isometric.is_some() || self.atan_tangent.is_some()
    }

    /// Borrow the defining isometric latitude when the requested ratio structurally matches the stored ratio.
    pub(crate) fn isometric_for(&self, axis_ratio: &Real) -> Option<&Real> {
        self.isometric
            .as_ref()
            .and_then(|(psi, ratio)| (ratio == axis_ratio).then_some(psi))
    }

    /// Preserve the angle and its defining relations while linking the new operation and original receipt.
    pub(crate) fn retained(
        original: &Self,
        parent: Receipt,
        context: &mut Context,
    ) -> Result<Self> {
        let mut latitude = original.clone();
        latitude.receipt = context.receipt(
            "retained latitude",
            vec![parent, original.receipt.clone()],
            Vec::new(),
            None,
        )?;
        Ok(latitude)
    }

    /// Validate the supplied angle against the closed latitude bounds and link the parent transformation.
    pub(crate) fn derived(angle: Angle, parent: Receipt, context: &mut Context) -> Result<Self> {
        let mut latitude = Self::new(angle, context)?;
        latitude.receipt = context.receipt(
            "derived latitude",
            vec![parent, latitude.receipt],
            Vec::new(),
            None,
        )?;
        Ok(latitude)
    }

    /// Validate both inclusive endpoints under the context policy, retaining the comparisons.
    /// Return a domain error for a proved out-of-range value or propagate an unresolved decision.
    pub fn new(angle: Angle, context: &mut Context) -> Result<Self> {
        context.checkpoint()?;
        let half_pi = (Real::pi() / Real::from(2))?;
        let mut decisions = Vec::new();
        if context.compare(
            "latitude >= -pi/2",
            angle.as_radians(),
            &(-&half_pi),
            &mut decisions,
        )? == Ordering::Less
            || context.compare(
                "latitude <= pi/2",
                angle.as_radians(),
                &half_pi,
                &mut decisions,
            )? == Ordering::Greater
        {
            return Err(Error::InvalidInput("latitude outside [-pi/2, pi/2]"));
        }
        let receipt = context.receipt("latitude domain", Vec::new(), decisions, None)?;
        Ok(Self {
            angle,
            receipt,
            isometric: None,
            atan_tangent: None,
        })
    }
    /// Validated angle (its validation certainty is in the receipt).
    pub fn angle(&self) -> &Angle {
        &self.angle
    }
    /// Retained latitude-domain evidence.
    pub fn receipt(&self) -> &Receipt {
        &self.receipt
    }
}

/// Longitude with an explicit unrolled or normalized interpretation.
#[derive(Clone, Debug)]
pub struct Longitude {
    /// Represented meridian, including retained turns on unrolled input.
    angle: Angle,
    /// Records whether signed wrapping was applied when constructing this value.
    wrapped: bool,
    /// Evidence inherited from an inverse or parameter selection, including on a selected pole meridian.
    receipt: Option<Receipt>,
    /// Shared chart and coordinate relation produced by the transverse inverse.
    transverse: Option<Arc<TransverseRelation>>,
}

/// Private joint inverse relation. Only a validated inverse can construct it.
#[derive(Clone, Debug)]
struct TransverseRelation {
    /// Radian longitude defining the chart used for this inverse.
    central_meridian: Real,
    /// Companion latitude in radians used to validate joint coordinate reuse.
    latitude: Real,
    /// Dimensionless transverse easting before scale and false easting are applied.
    eta: Real,
    /// Dimensionless transverse northing before scale and northing-origin adjustments.
    xi: Real,
}

impl Longitude {
    /// Import a bare angle with all turns and no inherited evidence.
    /// To normalize an existing longitude, use [`Self::wrap_signed`] directly.
    pub fn unrolled(angle: Angle) -> Self {
        Self {
            angle,
            wrapped: false,
            receipt: None,
            transverse: None,
        }
    }

    /// Return a longitude in `[-π, π)`, preserving any source receipt.
    ///
    /// The turn count must be certified even under an approximate policy.
    /// A scalar failure propagates as [`Error::Scalar`]. The context checks
    /// cancellation and work capacity before and after the reduction.
    /// A transverse chart proof applies only to the original represented
    /// longitude. Removing a turn can put the result outside that chart.
    pub fn wrap_signed(&self, context: &mut Context) -> Result<Self> {
        let radians = signed_radians(self.angle.as_radians(), context)?;
        let transverse = self
            .transverse
            .as_ref()
            .filter(|_| radians == *self.angle.as_radians())
            .cloned();
        Ok(Self {
            angle: Angle::radians(radians),
            wrapped: true,
            receipt: self.receipt.clone(),
            transverse,
        })
    }

    /// Attach the joint inverse relation to an unrolled chart longitude, binding it to the meridian and latitude.
    pub(crate) fn transverse_inverse(
        angle: Angle,
        central_meridian: Real,
        latitude: Real,
        eta: Real,
        xi: Real,
        receipt: Receipt,
    ) -> Self {
        Self {
            angle,
            wrapped: false,
            receipt: Some(receipt),
            transverse: Some(Arc::new(TransverseRelation {
                central_meridian,
                latitude,
                eta,
                xi,
            })),
        }
    }

    /// Accept the stored chart-range proof only for the same represented meridian and a nonapproximate receipt.
    pub(crate) fn transverse_range(&self, central_meridian: &Real) -> bool {
        self.transverse.as_ref().is_some_and(|proof| {
            proof.central_meridian == *central_meridian
                && self
                    .receipt()
                    .is_some_and(|receipt| receipt.certainty() != crate::Certainty::Approximate)
        })
    }

    /// Borrow the normalized easting and northing when the range proof applies and the latitude also matches.
    pub(crate) fn transverse_coordinates(
        &self,
        central_meridian: &Real,
        latitude: &Real,
    ) -> Option<(&Real, &Real)> {
        self.transverse
            .as_ref()
            .filter(|proof| self.transverse_range(central_meridian) && proof.latitude == *latitude)
            .map(|proof| (&proof.eta, &proof.xi))
    }

    /// Attach the producing operation’s evidence without changing the angle, wrapping or chart relation.
    /// When the meridian already has evidence, the supplied receipt must include it.
    pub(crate) fn with_receipt(mut self, receipt: Receipt) -> Self {
        self.receipt = Some(receipt);
        self
    }

    /// Evidence for an inverse-derived longitude or a central meridian from UTM selection.
    /// Direct angular ingress has no parent receipt. A clone carries the same
    /// input qualifications and numerical certainty into another position or chart.
    pub fn receipt(&self) -> Option<&Receipt> {
        self.receipt.as_ref()
    }
    /// Borrow the represented angle. The receipt and chart relation belong
    /// to the longitude and do not travel with a copy of this angle.
    pub fn angle(&self) -> &Angle {
        &self.angle
    }
    /// Whether construction normalized the value to [-pi, pi).
    pub fn is_wrapped(&self) -> bool {
        self.wrapped
    }
}

/// Reduce an absolute longitude or a chart-relative difference to `[-π, π)`.
/// The caller retains the evidence for the operands and the choice of origin.
pub(crate) fn signed_radians(value: &Real, context: &mut Context) -> Result<Real> {
    context.checkpoint()?;
    let pi = Real::pi();
    let radians = (value + &pi).rem_euclid_certified(&(&pi * Real::from(2)))? - pi;
    context.checkpoint()?;
    Ok(radians)
}
