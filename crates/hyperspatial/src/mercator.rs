//! Mercator parameters, native projected coordinates and spherical preparation.

use std::sync::Arc;

use hyperlattice::Point3;
use hyperreal::Real;

use crate::{
    Angle, Context, Ellipsoid, GeodeticPosition, GeodeticSource, InputProvenance, Latitude, Length,
    Longitude, Receipt, ReferenceFrame, Result,
};

/// Treatment of longitude relative to a projection's central meridian.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LongitudePolicy {
    /// Retain all turns in longitude and easting.
    Unrolled,
    /// Reject differences outside the half-open principal strip [-pi, pi).
    RejectOutsidePrincipal,
    /// Explicitly wrap differences to [-pi, pi); inverse returns that strip.
    WrapSigned,
}

/// Exact represented parameters; positive scale is validated when preparing.
#[derive(Clone, Debug)]
pub struct MercatorParameters {
    /// Central meridian, without implicit normalization.
    pub central_meridian: Longitude,
    /// Dimensionless positive scale factor.
    pub scale: Real,
    /// Easting at the central meridian, in metres.
    pub false_easting: Length,
    /// Northing at the equator, in metres.
    pub false_northing: Length,
    /// Required treatment of turns and the principal seam.
    pub longitude_policy: LongitudePolicy,
}

impl MercatorParameters {
    /// Greenwich origin, unit scale and zero false coordinates; policy is explicit.
    pub fn greenwich(longitude_policy: LongitudePolicy) -> Self {
        Self {
            central_meridian: Longitude::unrolled(Angle::radians(Real::zero())),
            scale: Real::one(),
            false_easting: Length::metres(Real::zero()),
            false_northing: Length::metres(Real::zero()),
            longitude_policy,
        }
    }
}

use crate::mercator_common::{self, Definition, Mercator};

/// Prepared exact spherical Mercator on the source ellipsoid's equatorial radius.
///
/// On a nonspherical surface this is pseudo-Mercator: geodetic latitude enters
/// spherical equations, so ellipsoidal conformality is not claimed. Both poles
/// are excluded; there is no Web tile clipping. Heights and reference identity
/// pass through unchanged. Clones share an immutable prepared identity.
#[derive(Clone, Debug)]
pub struct SphericalMercator(
    /// Shared pseudo-Mercator or spherical definition identifying its projected coordinates.
    Arc<Definition>,
);

impl SphericalMercator {
    /// Prepares `x = E0 + ak delta_lon`, `y = N0 + ak asinh(tan(latitude))`.
    pub fn new(
        ellipsoid: Arc<Ellipsoid>,
        reference: ReferenceFrame,
        parameters: MercatorParameters,
        context: &mut Context,
    ) -> Result<Self> {
        Ok(Self(Definition::new(
            ellipsoid,
            reference,
            parameters,
            "spherical Mercator definition",
            Vec::new(),
            context,
        )?))
    }
    /// WGS84 pseudo-Mercator parameters: a = 6378137 m, Greenwich, unit scale.
    ///
    /// This supplies projection parameters, not an EPSG registry or datum operation.
    /// The caller still names the terrestrial realization and coordinate epoch.
    pub fn web_mercator(
        reference: ReferenceFrame,
        policy: LongitudePolicy,
        context: &mut Context,
    ) -> Result<Self> {
        let ellipsoid = Arc::new(Ellipsoid::wgs84(context)?);
        Self::new(
            ellipsoid,
            reference,
            MercatorParameters::greenwich(policy),
            context,
        )
    }

    /// Source reference surface; its equatorial radius supplies the sphere radius.
    pub fn ellipsoid(&self) -> &Arc<Ellipsoid> {
        &self.0.ellipsoid
    }
    /// Source terrestrial frame/epoch, unchanged by projection.
    pub fn reference(&self) -> &ReferenceFrame {
        &self.0.reference
    }
    /// Immutable represented parameters and longitude policy.
    pub fn parameters(&self) -> &MercatorParameters {
        &self.0.parameters
    }
    /// Retained preparation and source-surface validation.
    pub fn receipt(&self) -> &Receipt {
        &self.0.receipt
    }
    /// Whether another projection is a clone of the same prepared definition.
    pub fn same_definition(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }

    /// Validates frame, surface and open latitude domain, then projects atomically.
    pub fn project(
        &self,
        source: &GeodeticPosition,
        context: &mut Context,
    ) -> Result<ProjectedPosition<Self>> {
        mercator_common::project(self, source, context)
    }
    /// Imports easting, northing and unchanged ellipsoidal height, all in metres.
    /// Strip policies require a relative longitude in `[-π, π)`. If the
    /// normalized comparison lacks a proof, the chart also compares the
    /// physical easting to the corresponding limit in metres. Only a
    /// certified equality can recover the western endpoint exactly.
    pub fn position(
        &self,
        coordinates: Point3,
        provenance: InputProvenance,
        context: &mut Context,
    ) -> Result<ProjectedPosition<Self>> {
        mercator_common::position(self, coordinates, provenance, context)
    }
    /// Inverts this prepared model. Wrapped longitude returns the central strip,
    /// without restoring discarded turns or claiming globally normalized longitude.
    pub fn unproject(
        &self,
        source: &ProjectedPosition<Self>,
        context: &mut Context,
    ) -> Result<GeodeticPosition> {
        mercator_common::unproject(self, source, context)
    }
    /// Projects all positions or fails without publishing a partial batch.
    pub fn project_batch(
        &self,
        positions: &[GeodeticPosition],
        context: &mut Context,
    ) -> Result<Vec<ProjectedPosition<Self>>> {
        context.batch(positions, |position, context| {
            self.project(position, context)
        })
    }
    /// Inverts all projected positions or fails without publishing a partial batch.
    pub fn unproject_batch(
        &self,
        positions: &[ProjectedPosition<Self>],
        context: &mut Context,
    ) -> Result<Vec<GeodeticPosition>> {
        context.batch(positions, |position, context| {
            self.unproject(position, context)
        })
    }
}

impl Mercator for SphericalMercator {
    /// Receipt label for the spherical forward map.
    const FORWARD: &'static str = "spherical Mercator forward";
    /// Receipt label for the spherical inverse map.
    const INVERSE: &'static str = "spherical Mercator inverse";
    /// Borrow the chart definition shared by clones and retained projected sources.
    fn definition(&self) -> &Arc<Definition> {
        &self.0
    }
    /// Reuse the defining northing for unit axis ratio, or evaluate asinh(tan(phi)).
    fn isometric(&self, latitude: &Latitude) -> Result<Real> {
        if let Some(psi) = latitude.isometric_for(&Real::one()) {
            return Ok(psi.clone());
        }
        Ok(latitude.angle().as_radians().clone().tan()?.asinh()?)
    }
    /// Invert normalized northing with unit axis ratio and retain its defining relation and
    /// open-domain evidence.
    fn inverse_latitude(
        &self,
        psi: Real,
        parent: Receipt,
        context: &mut Context,
    ) -> Result<Latitude> {
        Latitude::inverse_isometric(psi, Real::one(), parent, context)
    }
    /// Extract the projected source for a spherical inverse, when present.
    fn original(source: &GeodeticPosition) -> Option<&ProjectedPosition<Self>> {
        if let GeodeticSource::SphericalMercator(original) = source.source() {
            Some(original)
        } else {
            None
        }
    }
    /// Keep the projected coordinates and chart as the source of the geodetic result.
    fn retain(source: Arc<ProjectedPosition<Self>>) -> GeodeticSource {
        GeodeticSource::SphericalMercator(source)
    }
}

/// Projected easting/northing plus unchanged ellipsoidal height, all in metres.
///
/// The type parameter identifies the prepared projection family. Construction
/// and inverse operations belong to that family; private fields prevent
/// substituting an unrelated prepared definition or losing source qualification.
#[derive(Clone, Debug)]
pub struct ProjectedPosition<P> {
    /// Easting, northing and ellipsoidal height in metres.
    pub(crate) coordinates: Point3,
    /// Prepared chart whose identity is checked before unprojection.
    pub(crate) projection: P,
    /// Joint evidence from chart preparation and ingress or transformation.
    pub(crate) receipt: Receipt,
    /// Geodetic point retained by forward projection. Fresh projected ingress has none.
    pub(crate) source: Option<Arc<GeodeticPosition>>,
}

impl<P> ProjectedPosition<P> {
    /// Native Cartesian storage: x=easting, y=northing, z=ellipsoidal height.
    pub fn coordinates(&self) -> &Point3 {
        &self.coordinates
    }
    /// Prepared projection that gives these coordinates their meaning.
    pub fn projection(&self) -> &P {
        &self.projection
    }
    /// Numerical evidence and inherited source/model qualification.
    pub fn receipt(&self) -> &Receipt {
        &self.receipt
    }
    /// Original geodetic source, including unrolled turns, when constructed forward.
    pub fn source_geodetic(&self) -> Option<&GeodeticPosition> {
        self.source.as_deref()
    }
}
