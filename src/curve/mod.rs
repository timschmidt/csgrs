//! Constructive grammar over native Hypercurve carriers.

mod native;
/// Expose native constructors that keep filled regions distinct from open paths.
pub use native::*;

#[cfg(feature = "hershey-text")]
/// Build single-stroke text from compiled font data as native curve strings.
pub use hypercurve::hershey;
#[cfg(feature = "image-io")]
pub mod image;
#[cfg(feature = "metaballs")]
pub mod metaballs;
#[cfg(feature = "truetype-text")]
pub mod truetype;
