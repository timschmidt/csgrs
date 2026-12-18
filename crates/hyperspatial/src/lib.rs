#![doc = include_str!("../README.md")]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![warn(clippy::missing_docs_in_private_items)]

mod context;
mod ellipsoidal_mercator;
mod error;
mod evidence;
mod geodesy;
mod inverse;
mod local;
mod mercator;
mod mercator_common;
mod transverse_mercator;
mod units;
mod utm;

/// Applies one policy to new comparisons and charges checkpoints across calls.
///
pub use context::Context;
/// Caps checkpoints, elements per batch and evidence depth independently.
///
pub use context::Limits;
/// Projects nonpolar latitudes with the correction selected by the two spheroid axes.
///
pub use ellipsoidal_mercator::EllipsoidalMercator;
/// Distinguishes domain and frame errors from unresolved comparisons and exhausted work.
///
pub use error::Error;
/// Returns a completed spatial value or the typed failure that prevented construction.
///
pub use error::Result;
/// Identifies a branch comparison by its claim, ordered operands and predicate outcome.
///
pub use evidence::Decision;
/// Distinguishes exact model data, producer qualifications and unspecified accuracy.
///
pub use evidence::InputAccuracy;
/// Keeps the source description and stated accuracy together at coordinate entry.
///
pub use evidence::InputProvenance;
/// Shares decision history so a later strict transform retains earlier approximations.
///
pub use evidence::Receipt;
/// Locates a point in Earth-centred, Earth-fixed axes with its frame and provenance.
///
pub use geodesy::EcefPosition;
/// Distinguishes direct Cartesian input from a geodetic or anchored local construction.
///
pub use geodesy::EcefSource;
/// Represents a displacement that rotates between frames without origin translation.
///
pub use geodesy::EcefVector;
/// Defines a sphere, oblate spheroid or prolate spheroid using two positive radii.
///
pub use geodesy::Ellipsoid;
/// Couples normal coordinates to their surface, terrestrial reference and evidence.
///
pub use geodesy::GeodeticPosition;
/// Preserves direct input or the inverse construction and any selected pole meridian.
///
pub use geodesy::GeodeticSource;
/// Identifies the terrestrial realization and optional epoch used for compatibility checks.
///
pub use geodesy::ReferenceFrame;
/// Convert geodetic positions to Cartesian points without publishing a partial batch.
///
pub use geodesy::geodetic_to_ecef_batch;
/// Classifies predicate evidence separately from the physical accuracy of coordinates.
///
pub use hyperlimit::Certainty;
/// Controls whether an unresolved comparison may use a terminal approximation.
///
pub use hyperlimit::PredicatePolicy;
/// Carries native coordinate expressions whose ordering may require a fallible decision.
///
pub use hyperreal::Real;
/// Selects a longitude on the polar axis or reports an ambiguous inverse.
///
pub use inverse::PoleMeridian;
/// Apply one surface and pole convention to all Cartesian inputs or fail the batch.
///
pub use inverse::ecef_to_geodetic_batch;
/// Chooses east-north-up or north-east-down component order at a local anchor.
///
pub use local::LocalAxes;
/// Prepares an anchor whose clones share the same local coordinate system.
///
pub use local::LocalFrame;
/// Retains the prepared origin and orientation required to recover a Cartesian point.
///
pub use local::LocalPosition;
/// Carries local displacement components and the frame needed to rotate them back.
///
pub use local::LocalVector;
/// Preserves turns, rejects a longitude outside the principal strip or wraps it.
///
pub use mercator::LongitudePolicy;
/// Selects a central meridian, scale, false coordinates and longitude convention.
///
pub use mercator::MercatorParameters;
/// Binds map coordinates and height to the prepared projection used for inversion.
///
pub use mercator::ProjectedPosition;
/// Uses spherical equations even on a nonspherical model, giving pseudo-Mercator there.
///
pub use mercator::SphericalMercator;
/// Includes both poles but excludes equatorial points 90 degrees from the central meridian.
///
pub use transverse_mercator::SphericalTransverseMercator;
/// Selects whether to wrap the longitude difference before checking chart limits.
///
pub use transverse_mercator::TransverseLongitudePolicy;
/// Sets the latitude of origin, central meridian, scale, offsets and chart policy.
///
pub use transverse_mercator::TransverseMercatorParameters;
/// Keeps full turns when converting angular input to radians.
///
pub use units::Angle;
/// Admits geodetic latitudes up to and including both poles.
///
pub use units::Latitude;
/// Expresses linear coordinates and signed ellipsoidal heights in metres.
///
pub use units::Length;
/// Makes retention or normalization of longitude turns explicit.
///
pub use units::Longitude;
/// Records which UTM hemisphere applies, assigning the equator to the north.
///
pub use utm::Hemisphere;
/// Retains the decisions behind angular zone selection, including regional exceptions.
///
pub use utm::UtmSelection;
/// Identifies a zone by number from 1 through 60 without projecting a point.
///
pub use utm::UtmZone;
