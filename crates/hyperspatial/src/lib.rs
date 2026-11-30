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

pub use context::{Context, Limits};
pub use ellipsoidal_mercator::EllipsoidalMercator;
pub use error::{Error, Result};
pub use evidence::{Decision, InputAccuracy, InputProvenance, Receipt};
pub use geodesy::{
    EcefPosition, EcefSource, EcefVector, Ellipsoid, GeodeticPosition, GeodeticSource,
    ReferenceFrame, geodetic_to_ecef_batch,
};
pub use hyperlimit::{Certainty, PredicatePolicy};
pub use hyperreal::Real;
pub use inverse::{PoleMeridian, ecef_to_geodetic_batch};
pub use local::{LocalAxes, LocalFrame, LocalPosition, LocalVector};
pub use mercator::{LongitudePolicy, MercatorParameters, ProjectedPosition, SphericalMercator};
pub use transverse_mercator::{
    SphericalTransverseMercator, TransverseLongitudePolicy, TransverseMercatorParameters,
};
pub use units::{Angle, Latitude, Length, Longitude};
pub use utm::{Hemisphere, UtmSelection, UtmZone};
