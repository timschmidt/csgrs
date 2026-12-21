//! Shared Mercator domain, identity, longitude and evidence enforcement.
use crate::{
    Angle, Certainty, Context, Decision, Ellipsoid, Error, GeodeticPosition, GeodeticSource,
    InputProvenance, Latitude, Length, Longitude, LongitudePolicy, MercatorParameters,
    ProjectedPosition, Receipt, ReferenceFrame, Result,
};
use hyperlattice::Point3;
use hyperreal::Real;
use std::{cmp::Ordering, sync::Arc};

/// Immutable chart parameters and validation evidence shared by a prepared projection.
#[derive(Debug)]
pub(crate) struct Definition {
    /// Source surface used for compatibility checks and the equatorial scale.
    pub(crate) ellipsoid: Arc<Ellipsoid>,
    /// Terrestrial realization and optional epoch required of incoming geodetic points.
    pub(crate) reference: ReferenceFrame,
    /// Chart origin, offsets and longitude policy used in both directions.
    pub(crate) parameters: MercatorParameters,
    /// Product of equatorial radius and the validated positive scale, in metres.
    scale_radius: Real,
    /// Definition evidence inherited by points produced or imported in the chart.
    pub(crate) receipt: Receipt,
}

/// Internal latitude laws and source recipes for the two longitudinal Mercator families.
pub(crate) trait Mercator: Clone {
    /// Operation name recorded when publishing a projected position.
    const FORWARD: &'static str;
    /// Operation name recorded when recovering geodetic coordinates.
    const INVERSE: &'static str;
    /// Borrow the shared chart handle used for scale, domain checks and prepared identity.
    fn definition(&self) -> &Arc<Definition>;
    /// Return the family-specific dimensionless northing for an interior latitude.
    fn isometric(&self, latitude: &Latitude) -> Result<Real>;
    /// Recover latitude from normalized northing and inherit the parent inverse receipt.
    fn inverse_latitude(
        &self,
        psi: Real,
        parent: Receipt,
        context: &mut Context,
    ) -> Result<Latitude>;
    /// Borrow a retained projected input of this family when the geodetic point came from its
    /// inverse.
    fn original(source: &GeodeticPosition) -> Option<&ProjectedPosition<Self>>;
    /// Bind the projected point to the inverse construction recipe for this family.
    fn retain(source: Arc<ProjectedPosition<Self>>) -> GeodeticSource;
}

impl Definition {
    /// Check positive scale and attach the supplied family decisions, surface and meridian
    /// receipts.
    pub(crate) fn new(
        ellipsoid: Arc<Ellipsoid>,
        reference: ReferenceFrame,
        parameters: MercatorParameters,
        operation: &'static str,
        mut decisions: Vec<Decision>,
        context: &mut Context,
    ) -> Result<Arc<Self>> {
        if context.compare(
            "Mercator scale > 0",
            &parameters.scale,
            &Real::zero(),
            &mut decisions,
        )? != Ordering::Greater
        {
            return Err(Error::InvalidInput("Mercator scale must be positive"));
        }
        let scale_radius = ellipsoid.equatorial_radius().as_metres() * &parameters.scale;
        let mut parents = vec![ellipsoid.receipt().clone()];
        parents.extend(parameters.central_meridian.receipt().cloned());
        let receipt = context.receipt(operation, parents, decisions, None)?;
        Ok(Arc::new(Self {
            ellipsoid,
            reference,
            parameters,
            scale_radius,
            receipt,
        }))
    }
    /// Check the western then eastern limit of the relative strip. Projected
    /// ingress can also prove a bound in metres if normalization obscures it.
    /// Only a certified physical equality recovers the western endpoint.
    fn principal_domain(
        &self,
        mut delta: Real,
        easting: Option<&Real>,
        context: &mut Context,
        decisions: &mut Vec<Decision>,
    ) -> Result<Real> {
        let pi = Real::pi();
        let policy = if easting.is_some() {
            context.policy().certified_only()
        } else {
            context.policy()
        };
        for (bound, claim, physical_claim, inclusive) in [
            (
                -&pi,
                "Mercator delta longitude >= -pi",
                "Mercator easting >= western limit",
                true,
            ),
            (
                pi,
                "Mercator delta longitude < pi",
                "Mercator easting < eastern limit",
                false,
            ),
        ] {
            let mut result = context.compare_with_policy(claim, &delta, &bound, policy, decisions);
            if let Some(x) = easting
                && matches!(result, Err(Error::Unknown { .. }))
            {
                // The positive factor a*k preserves ordering in metres.
                let limit = self.parameters.false_easting.as_metres() + &self.scale_radius * &bound;
                result = context.compare_with_policy(physical_claim, x, &limit, policy, decisions);
                if inclusive && matches!(result, Ok(Ordering::Equal)) {
                    delta = bound;
                } else if matches!(result, Err(Error::Unknown { .. })) && policy != context.policy()
                {
                    // Only the original angular comparison may use the
                    // terminal. Its estimate cannot replace the quotient.
                    result = context.compare(claim, &delta, &bound, decisions);
                }
            }
            let order = result?;
            let outside = if inclusive {
                order == Ordering::Less
            } else {
                order != Ordering::Less
            };
            if outside {
                return Err(Error::InvalidInput(
                    "outside Mercator principal longitude strip",
                ));
            }
        }
        Ok(delta)
    }

    /// Remove false easting and scale, enforce the selected strip and restore the central
    /// meridian.
    fn inverse_longitude(
        &self,
        easting: &Real,
        context: &mut Context,
        decisions: &mut Vec<Decision>,
    ) -> Result<Real> {
        let mut delta =
            ((easting - self.parameters.false_easting.as_metres()) / &self.scale_radius)?;
        if self.parameters.longitude_policy != LongitudePolicy::Unrolled {
            delta = self.principal_domain(delta, Some(easting), context, decisions)?;
        }
        Ok(self.parameters.central_meridian.angle().as_radians() + delta)
    }
}

/// Validate frame, surface, open latitude and longitude treatment. A certified
/// same-definition inverse can replay its stored coordinates. Otherwise apply the family law
/// and current chart parameters.
pub(crate) fn project<P: Mercator>(
    projection: &P,
    source: &GeodeticPosition,
    context: &mut Context,
) -> Result<ProjectedPosition<P>> {
    let definition = projection.definition();
    context.checkpoint()?;
    let mut decisions = Vec::new();
    definition
        .reference
        .compatible(source.reference(), context, &mut decisions)?;
    definition
        .ellipsoid
        .compatible(source.ellipsoid(), context, &mut decisions)?;
    let latitude = source.latitude().angle().as_radians();
    let half_pi = (Real::pi() / Real::from(2))?;
    if !source.latitude().has_open_domain() {
        match context.compare(
            "Mercator abs(latitude) < pi/2",
            &latitude.abs(),
            &half_pi,
            &mut decisions,
        )? {
            Ordering::Less => {}
            Ordering::Equal => {
                return Err(Error::ProjectionSingularity(
                    "Mercator at a geographic pole",
                ));
            }
            Ordering::Greater => {
                return Err(Error::InvalidInput("Mercator latitude outside poles"));
            }
        }
    }
    let mut delta = source.longitude().angle().as_radians()
        - definition.parameters.central_meridian.angle().as_radians();
    match definition.parameters.longitude_policy {
        LongitudePolicy::Unrolled => {}
        LongitudePolicy::RejectOutsidePrincipal => {
            delta = definition.principal_domain(delta, None, context, &mut decisions)?;
        }
        LongitudePolicy::WrapSigned => {
            delta = Longitude::wrap_signed(Angle::radians(delta), context)?
                .angle()
                .as_radians()
                .clone()
        }
    }
    let coordinates = if let Some(original) = P::original(source)
        && Arc::ptr_eq(definition, original.projection().definition())
        && source.receipt().certainty() != Certainty::Approximate
    {
        // A certified inverse retains the represented source relation.
        original.coordinates().clone()
    } else {
        let isometric = projection.isometric(source.latitude())?;
        Point3::new(
            definition.parameters.false_easting.as_metres() + &definition.scale_radius * delta,
            definition.parameters.false_northing.as_metres() + &definition.scale_radius * isometric,
            source.height().as_metres().clone(),
        )
    };
    let receipt = context.receipt(
        P::FORWARD,
        vec![definition.receipt.clone(), source.receipt().clone()],
        decisions,
        None,
    )?;
    Ok(ProjectedPosition {
        coordinates,
        projection: projection.clone(),
        receipt,
        source: Some(Arc::new(source.clone())),
    })
}

/// Import three projected coordinates in metres after validating the easting for this chart.
/// Record explicit ingress provenance.
pub(crate) fn position<P: Mercator>(
    projection: &P,
    coordinates: Point3,
    provenance: InputProvenance,
    context: &mut Context,
) -> Result<ProjectedPosition<P>> {
    let definition = projection.definition();
    context.checkpoint()?;
    let mut decisions = Vec::new();
    definition.inverse_longitude(&coordinates.x, context, &mut decisions)?;
    let receipt = context.receipt(
        "Mercator projected input",
        vec![definition.receipt.clone()],
        decisions,
        Some(provenance),
    )?;
    Ok(ProjectedPosition {
        coordinates,
        projection: projection.clone(),
        receipt,
        source: None,
    })
}

/// Require the same prepared chart and recover longitude under its seam convention. Reuse a
/// certified forward latitude or invert normalized northing. Retain height, origin and
/// evidence.
pub(crate) fn unproject<P: Mercator>(
    projection: &P,
    source: &ProjectedPosition<P>,
    context: &mut Context,
) -> Result<GeodeticPosition> {
    context.checkpoint()?;
    let definition = projection.definition();
    if !Arc::ptr_eq(definition, source.projection().definition()) {
        return Err(Error::ProjectionMismatch);
    }
    let mut decisions = Vec::new();
    let longitude = definition.inverse_longitude(&source.coordinates.x, context, &mut decisions)?;
    let receipt = context.receipt(
        P::INVERSE,
        vec![definition.receipt.clone(), source.receipt.clone()],
        decisions,
        None,
    )?;
    let latitude = if let Some(original) = source.source_geodetic()
        && source.receipt().certainty() != Certainty::Approximate
    {
        Latitude::retained(original.latitude(), receipt, context)?
    } else {
        let psi = ((&source.coordinates.y - definition.parameters.false_northing.as_metres())
            / &definition.scale_radius)?;
        projection.inverse_latitude(psi, receipt, context)?
    };
    let receipt = latitude.receipt().clone();
    Ok(GeodeticPosition {
        latitude,
        longitude: Longitude::unrolled(Angle::radians(longitude)).with_receipt(receipt.clone()),
        height: Length::metres(source.coordinates.z.clone()),
        ellipsoid: definition.ellipsoid.clone(),
        reference: definition.reference.clone(),
        receipt,
        source: P::retain(Arc::new(source.clone())),
    })
}
