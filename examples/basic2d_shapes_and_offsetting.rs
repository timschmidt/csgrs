//! Basic 2D curves, including offset variants, exported as flat STL files.
//! Requires `curve,stl-io`; `offset` enables two additional outputs. Circular
//! profiles are sampled polygons. Require certified construction and triangulation
//! decisions. The optional offsets use Hypercurve's principal policy and do
//! not return separate receipts. Binary STL omits history and can round
//! coordinates. Writes or replaces files beneath the working directory.

use csgrs::{GeometryContext, curve, io::stl::to_stl_binary};
use hypercurve::CurveRegion2;
use hyperlattice::Real;
use std::{fs, path::Path};

/// Relative output directory for planar triangulations serialized as binary STL.
const PATH: &str = "stl/examples/basic2d_shapes";

/// Exports a square, sampled disk, polygonal annulus and sampled keyhole.
/// With `offset`, also expands the square using bounded miter joins and contracts
/// the sampled disk using round joins. Errors panic; earlier files are not rolled back.
fn main() {
    fs::create_dir_all(PATH).unwrap();

    let square = curve::square(2.0, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid planar fixture");
    let circle = curve::circle(1.0, 64, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid planar fixture");
    let ring = curve::ring(r(2.0), r(0.25), 64, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("certified ring Boolean");
    let keyhole = curve::keyhole(r(1.0), r(0.4), r(1.5), 32, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("certified keyhole Boolean");

    write_curve(&square, "square");
    write_curve(&circle, "circle");
    write_curve(&ring, "ring");
    write_curve(&keyhole, "keyhole");

    #[cfg(feature = "offset")]
    {
        write_curve(
            &square
                .offset(
                    r(0.2),
                    &hypercurve::OffsetCornerStyle2::Miter { limit: r(4.0) },
                )
                .expect("square offset"),
            "square_offset_out",
        );
        write_curve(
            &circle
                .offset(r(-0.15), &hypercurve::OffsetCornerStyle2::Round)
                .expect("circle offset"),
            "circle_offset_in",
        );
    }
}

/// Promotes each finite binary64 fixture value exactly; nonfinite values panic.
fn r(value: f64) -> Real {
    Real::try_from(value).expect("example values must be finite")
}

/// Require certified triangulation decisions before projecting to binary STL.
/// The flat surface need not enclose a solid. Triangulation, certification,
/// export or write failures panic. The file omits construction evidence.
fn write_curve(region: &CurveRegion2, name: &str) {
    fs::write(
        Path::new(PATH).join(name).with_extension("stl"),
        to_stl_binary(
            &curve::triangulate(region, csgrs::GeometryContext::STRICT)
                .and_then(csgrs::GeometryOutcome::require_certified)
                .unwrap(),
            name,
        )
        .unwrap(),
    )
    .unwrap();
}
