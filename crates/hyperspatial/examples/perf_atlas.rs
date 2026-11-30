//! Performance atlas for Hyperspatial: exact geodesy, map projections and
//! local frames. Covers geodetic/ECEF conversion in both directions, the
//! closest-point inverse near its degenerate sets, ENU frames and chained
//! round trips, spherical, ellipsoidal and transverse Mercator in both
//! directions, and UTM zone selection.
//!
//! Sweeps vary point count, coordinate precision, northing magnitude,
//! round-trip count and dyadic displacements near inverse and chart
//! degeneracies. Angular inputs include binary64 radians, whole degrees,
//! seven-decimal degrees and rational radians. Cartesian inputs include
//! integer and binary64 metres and exact forward-conversion results.
//! Reference surfaces include WGS84, a sphere and a prolate ellipsoid.
//!
//! Coordinate workloads require the lossy binary64 display of each returned
//! coordinate to succeed. Their retained results keep the exact positions,
//! frame or projection, and evidence. The resource reader sums nodes across
//! coordinates, reports maximum depth and stored rational width, and omits the
//! shape if any scalar traversal exceeds its node cap. UTM returns discrete
//! selections and reports the count and maximum receipt depth.
//!
//! Run through `scripts/perf-atlas/run.sh`, or directly:
//! `cargo run --release -p hyperspatial --all-features --example perf_atlas -- --out atlas.json [--quick] [--resources]`.
use std::f64::consts::PI;
use std::sync::Arc;

use hyperlattice::Point3;
use hyperreal::Rational;
use hyperspatial::{
    Angle, Context, EcefPosition, Ellipsoid, EllipsoidalMercator, GeodeticPosition, InputAccuracy,
    InputProvenance, Latitude, Length, Limits, LocalAxes, LocalFrame, LocalPosition, Longitude,
    LongitudePolicy, MercatorParameters, PoleMeridian, PredicatePolicy, ProjectedPosition, Real,
    ReferenceFrame, SphericalMercator, SphericalTransverseMercator, TransverseLongitudePolicy,
    TransverseMercatorParameters, UtmSelection, ecef_to_geodetic_batch, geodetic_to_ecef_batch,
};
use perf_atlas::{Atlas, Checked, Rng, Shape, Shaped, powers_of_two};

/// Heap accounting for `--resources` runs; only this atlas binary installs it.
#[global_allocator]
static ALLOCATOR: perf_atlas::CountingAllocator = perf_atlas::CountingAllocator;

/// WGS84 equatorial radius in metres, for generating Cartesian inputs.
const A: f64 = 6_378_137.0;

/// Angle representations of geodetic inputs.
const ANGLE_KINDS: [&str; 4] = [
    "binary64 radians",
    "whole degrees",
    "7-decimal degrees",
    "rational radians",
];

/// Use strict predicates with 2^40 checkpoints and at most 2^24 positions per native batch.
/// Chained conversions remain subject to the default evidence-depth limit.
fn context() -> Context {
    Context::new(
        PredicatePolicy::STRICT,
        Limits {
            max_steps: 1 << 40,
            max_batch_len: 1 << 24,
            ..Limits::default()
        },
    )
}

/// Name the common fixed terrestrial frame used for fixtures without an epoch.
fn reference() -> ReferenceFrame {
    ReferenceFrame::fixed("perf-atlas:static-earth").expect("valid frame name")
}

/// Mark the generated coordinates as exact relative to the represented input model.
fn provenance() -> InputProvenance {
    InputProvenance::new("perf atlas input", InputAccuracy::ExactModel)
}

/// Embed a signed integer coordinate or scale exactly.
fn int(value: i64) -> Real {
    Real::from(value)
}

/// Reduce a signed numerator over a positive denominator into an exact scalar.
fn frac(numerator: i64, denominator: u64) -> Real {
    Real::new(Rational::fraction(numerator, denominator).expect("nonzero denominator"))
}

/// Import a finite binary64 fixture value as its exact binary rational.
fn dyadic(value: f64) -> Real {
    Real::try_from(value).expect("finite input")
}

/// `2^-k` as an exact real.
fn pow2_neg(k: u32) -> Real {
    let mut out = Real::one();
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        out = (out / int(1 << step)).expect("nonzero power of two");
        left -= step;
    }
    out
}

/// `2^k` as an exact real.
fn pow2(k: u32) -> Real {
    let mut out = Real::one();
    let mut left = k;
    while left > 0 {
        let step = left.min(62);
        out *= int(1 << step);
        left -= step;
    }
    out
}

/// Draw a positive proper fraction in lowest terms with a `bits`-bit numerator.
/// The dyadic denominator is exactly `2^bits`. The general rational denominator
/// is odd and has `bits + 1` bits. Resample the numerator until it is coprime.
fn coordinate_fraction(kind: &str, bits: u32, rng: &mut Rng) -> Real {
    assert!(bits > 0);
    let draw = |rng: &mut Rng| -> Rational { rng.decimal(bits).parse().expect("positive integer") };
    match kind {
        "dyadic" => {
            let mut numerator = draw(rng);
            if !numerator.numerator().bit(0) {
                numerator = numerator + Rational::one();
            }
            (Real::new(numerator) / pow2(bits)).expect("positive power of two")
        }
        "rational" => {
            let denominator = draw(rng) * Rational::from(2) + Rational::one();
            loop {
                let ratio = draw(rng) / &denominator;
                if ratio.denominator() == denominator.numerator() {
                    return Real::new(ratio);
                }
            }
        }
        other => unreachable!("unknown coordinate fraction {other}"),
    }
}

/// Prepare WGS84 or a sphere or prolate spheroid with the same equatorial radius.
fn surface(kind: &str) -> Arc<Ellipsoid> {
    let mut c = context();
    Arc::new(
        match kind {
            "sphere" => Ellipsoid::sphere(Length::metres(int(6_378_137)), &mut c),
            // A prolate surface 0.3% longer along the polar axis.
            "prolate" => Ellipsoid::from_axes(
                Length::metres(int(6_378_137)),
                Length::metres(int(6_397_271)),
                &mut c,
            ),
            "WGS84" => Ellipsoid::wgs84(&mut c),
            other => unreachable!("unknown surface {other}"),
        }
        .expect("valid ellipsoid"),
    )
}

/// An angle of about `degrees` in one representation.
fn angle(kind: &str, degrees: f64, rng: &mut Rng) -> Angle {
    match kind {
        "binary64 radians" => Angle::radians(dyadic(degrees.to_radians())),
        "whole degrees" => Angle::degrees(int(degrees.round() as i64)),
        "7-decimal degrees" => Angle::degrees(frac((degrees * 1e7).round() as i64, 10_000_000)),
        "rational radians" => {
            let q = rng.range(1 << 15, 1 << 16);
            Angle::radians(frac(
                (degrees.to_radians() * q as f64).round() as i64,
                q as u64,
            ))
        }
        other => unreachable!("unknown angle kind {other}"),
    }
}

/// A height of about `metres` in the representation family of `kind`.
fn height(kind: &str, metres: f64) -> Length {
    Length::metres(match kind {
        "binary64 radians" => dyadic(metres),
        "7-decimal degrees" => frac((metres * 1000.0).round() as i64, 1000),
        _ => int(metres.round() as i64),
    })
}

/// Construct an unrolled geodetic position from the chosen angle and height encodings.
fn geodetic_at(
    kind: &str,
    latitude: f64,
    longitude: f64,
    metres: f64,
    surface: &Arc<Ellipsoid>,
    rng: &mut Rng,
) -> GeodeticPosition {
    let mut c = context();
    GeodeticPosition::new(
        Latitude::new(angle(kind, latitude, rng), &mut c).expect("latitude in range"),
        Longitude::unrolled(angle(kind, longitude, rng)),
        height(kind, metres),
        surface.clone(),
        reference(),
        provenance(),
        &mut c,
    )
    .expect("valid geodetic input")
}

/// A random terrestrial position: latitude within ±85°, longitude within
/// ±`lon` degrees, height between -100 m and 9 km.
fn geodetic(kind: &str, lon: f64, surface: &Arc<Ellipsoid>, rng: &mut Rng) -> GeodeticPosition {
    let latitude = (rng.unit() * 2.0 - 1.0) * 85.0;
    let longitude = (rng.unit() * 2.0 - 1.0) * lon;
    let metres = rng.unit() * 9100.0 - 100.0;
    geodetic_at(kind, latitude, longitude, metres, surface, rng)
}

/// Generate an ordered batch sharing one ellipsoid and fixed reference frame.
fn geodetics(
    kind: &str,
    n: usize,
    lon: f64,
    surface: &Arc<Ellipsoid>,
    rng: &mut Rng,
) -> Vec<GeodeticPosition> {
    (0..n).map(|_| geodetic(kind, lon, surface, rng)).collect()
}

/// Import exact Cartesian metres as a fresh position in the fixture frame.
fn ecef(point: Point3) -> EcefPosition {
    EcefPosition::new(point, reference(), provenance(), &mut context()).expect("valid ECEF input")
}

/// A random Cartesian point near the surface, in one representation:
/// integer metres, binary64 metres, or the exact output of a forward
/// conversion of a 7-decimal-degree position.
fn cartesian(kind: &str, surface: &Arc<Ellipsoid>, rng: &mut Rng) -> EcefPosition {
    if kind == "forward-converted coordinates" {
        return geodetic("7-decimal degrees", 179.0, surface, rng)
            .to_ecef(&mut context())
            .expect("forward conversion");
    }
    let latitude = (rng.unit() * 2.0 - 1.0) * 1.45;
    let longitude = (rng.unit() * 2.0 - 1.0) * 3.1;
    let radius = A + rng.unit() * 9100.0 - 100.0;
    let xyz = [
        radius * latitude.cos() * longitude.cos(),
        radius * latitude.cos() * longitude.sin(),
        radius * latitude.sin(),
    ];
    let [x, y, z] = xyz.map(|v| {
        if kind.starts_with("binary64") {
            dyadic(v)
        } else {
            int(v.round() as i64)
        }
    });
    ecef(Point3::new(x, y, z))
}

/// Offset a WGS84 polar-axis, medial-disk, centre or disk-rim witness. The
/// centre and rim cases move along three and two coordinate axes respectively.
fn inverse_fixture(kind: &str, s: &Ellipsoid, eps: Real) -> Point3 {
    let a = s.equatorial_radius().as_metres().clone();
    let b = s.polar_radius().as_metres().clone();
    // The medial disk has radius (a^2 - b^2) / a.
    let rim = ((&a * &a - &b * &b) / a.clone()).expect("positive radius");
    match kind {
        "near polar axis" => Point3::new(eps, Real::zero(), b + int(1000)),
        "near medial disk" => Point3::new((rim / int(2)).expect("nonzero"), Real::zero(), eps),
        "near centre" => Point3::new(eps.clone(), eps.clone(), eps),
        "near medial disk rim" => Point3::new(rim + eps.clone(), Real::zero(), eps),
        other => unreachable!("unknown inverse fixture {other}"),
    }
}

// ------------------------------------------------------------------ shapes

/// Sum of expression nodes, deepest expression and largest stored rational.
fn reals_shape<'a>(values: impl Iterator<Item = &'a Real>) -> Option<Shape> {
    perf_atlas::Shape::from_scalars(values, 1 << 20, perf_atlas::ScalarNodes::Sum)
}

/// Borrow the three Cartesian components in XYZ order.
fn point_reals(point: &Point3) -> [&Real; 3] {
    [&point.x, &point.y, &point.z]
}

/// Borrow angular components in radians and signed height in metres.
fn geodetic_reals(position: &GeodeticPosition) -> [&Real; 3] {
    [
        position.latitude().angle().as_radians(),
        position.longitude().angle().as_radians(),
        position.height().as_metres(),
    ]
}

/// Measure Cartesian components across the returned Earth-centered positions.
fn ecef_shape(result: &Checked<Vec<EcefPosition>>) -> Option<Shape> {
    let values = result.as_ref().ok()?;
    reals_shape(values.iter().flat_map(|p| point_reals(p.coordinates())))
}

/// Measure the three Earth-centered coordinates of one successful conversion.
fn one_ecef_shape(result: &Checked<EcefPosition>) -> Option<Shape> {
    let value = result.as_ref().ok()?;
    reals_shape(point_reals(value.coordinates()).into_iter())
}

/// Accumulate scalar graphs for latitude, longitude and height across the returned positions.
fn geodetic_shape(result: &Checked<Vec<GeodeticPosition>>) -> Option<Shape> {
    let values = result.as_ref().ok()?;
    reals_shape(values.iter().flat_map(geodetic_reals))
}

/// Measure the projected Cartesian components for the selected projection.
fn projected_shape<P>(result: &Checked<Vec<ProjectedPosition<P>>>) -> Option<Shape> {
    let values = result.as_ref().ok()?;
    reals_shape(values.iter().flat_map(|p| point_reals(p.coordinates())))
}

/// Count discrete selections and report their maximum receipt depth, including zero for an empty batch.
fn utm_shape(result: &Checked<Vec<UtmSelection>>) -> Option<Shape> {
    let values = result.as_ref().ok()?;
    Some(Shape {
        nodes: values.len() as u64,
        depth: values
            .iter()
            .map(|s| s.receipt().depth() as u64)
            .max()
            .unwrap_or(0),
        bits: 0,
    })
}

// ----------------------------------------------------------------- forcing

/// Require all three Cartesian components to have a lossy binary64 display.
fn shown_point(point: &Point3) -> bool {
    point.to_f64_array_lossy().is_some()
}

/// Display latitude and longitude in radians and height in metres, stopping on failure.
fn shown_geodetic(position: &GeodeticPosition) -> bool {
    geodetic_reals(position)
        .iter()
        .all(|value| value.to_f64_lossy().is_some())
}

/// Require successful display for the entire batch and retain its exact contents.
fn forced<T>(result: hyperspatial::Result<Vec<T>>, shown: impl Fn(&T) -> bool) -> Checked<Vec<T>> {
    let values = result.map_err(|e| e.to_string())?;
    if values.iter().all(shown) {
        Ok(values)
    } else {
        Err("f64 display failed".into())
    }
}

/// Keep the successful exact object after display or report the operation or display failure.
fn forced_one<T>(result: hyperspatial::Result<T>, shown: impl Fn(&T) -> bool) -> Checked<T> {
    let value = result.map_err(|e| e.to_string())?;
    if shown(&value) {
        Ok(value)
    } else {
        Err("f64 display failed".into())
    }
}

/// Translate and rotate the inputs in order in one context. Keep the local
/// positions with their anchors and ECEF sources through resource measurement.
fn local_positions(
    frame: &LocalFrame,
    points: &[EcefPosition],
) -> Shaped<Checked<Vec<LocalPosition>>> {
    let mut c = context();
    let result = points
        .iter()
        .map(|p| {
            forced_one(frame.to_local_position(p, &mut c), |local| {
                shown_point(local.coordinates())
            })
        })
        .collect();
    Shaped::new(result, |out| {
        reals_shape(
            out.as_ref()
                .ok()?
                .iter()
                .flat_map(|p| point_reals(p.coordinates())),
        )
    })
}

/// Display a single forward result and keep its projection definition, source and receipt.
fn measured_projection<P>(
    result: hyperspatial::Result<ProjectedPosition<P>>,
) -> Shaped<Checked<ProjectedPosition<P>>> {
    Shaped::new(
        forced_one(result, |p| shown_point(p.coordinates())),
        |out| reals_shape(point_reals(out.as_ref().ok()?.coordinates()).into_iter()),
    )
}

/// Display one inverse result and measure its angular coordinates and height.
fn measured_geodetic(
    result: hyperspatial::Result<GeodeticPosition>,
) -> Shaped<Checked<GeodeticPosition>> {
    Shaped::new(forced_one(result, shown_geodetic), |out| {
        reals_shape(geodetic_reals(out.as_ref().ok()?).into_iter())
    })
}

/// Prepare WGS84 pseudo-Mercator with unrolled longitude and Greenwich origin.
fn web_mercator() -> SphericalMercator {
    SphericalMercator::web_mercator(reference(), LongitudePolicy::Unrolled, &mut context())
        .expect("valid projection")
}

/// Prepare the native isometric-latitude projection on the selected surface.
fn ellipsoidal_mercator(kind: &str) -> EllipsoidalMercator {
    EllipsoidalMercator::new(
        surface(kind),
        reference(),
        MercatorParameters::greenwich(LongitudePolicy::Unrolled),
        &mut context(),
    )
    .expect("valid projection")
}

/// Prepare a spherical Greenwich transverse chart that rejects longitudes outside its domain.
fn transverse() -> SphericalTransverseMercator {
    SphericalTransverseMercator::new(
        Length::metres(int(6_378_137)),
        reference(),
        TransverseMercatorParameters::greenwich(TransverseLongitudePolicy::RejectOutsideChart),
        &mut context(),
    )
    .expect("valid projection")
}

/// Projected coordinates for fresh inverse ingress: integer metres within
/// `|x| <= x_max`, `|y| <= y_max`, binary64 metres, or the exact output of a forward
/// projection of a 7-decimal-degree position.
fn projected_coordinates(
    kind: &str,
    x_max: f64,
    y_max: f64,
    forward: impl Fn(&GeodeticPosition) -> Point3,
    surface: &Arc<Ellipsoid>,
    lon: f64,
    rng: &mut Rng,
) -> Point3 {
    if kind == "forward-converted coordinates" {
        return forward(&geodetic("7-decimal degrees", lon, surface, rng));
    }
    let x = (rng.unit() * 2.0 - 1.0) * x_max;
    let y = (rng.unit() * 2.0 - 1.0) * y_max;
    let h = rng.unit() * 9100.0 - 100.0;
    if kind.starts_with("binary64") {
        Point3::new(dyadic(x), dyadic(y), dyadic(h))
    } else {
        Point3::new(
            int(x.round() as i64),
            int(y.round() as i64),
            int(h.round() as i64),
        )
    }
}

/// Place a point at a positive angular gap south of the north pole, with a
/// longitude in whole degrees and unchanged ellipsoidal height of 100 metres.
fn near_pole(surface: Arc<Ellipsoid>, gap: Real, longitude: i64) -> GeodeticPosition {
    let mut c = context();
    let latitude = (Real::pi() / int(2)).expect("nonzero") - gap;
    GeodeticPosition::new(
        Latitude::new(Angle::radians(latitude), &mut c).expect("latitude in range"),
        Longitude::unrolled(Angle::degrees(int(longitude))),
        Length::metres(int(100)),
        surface,
        reference(),
        provenance(),
        &mut c,
    )
    .expect("valid near-pole position")
}

/// Prepare the requested chart and its source outside each measurement.
/// The measured callback projects and displays a point at exactly 2^-k radians from the pole.
fn pole_sweep<P>(
    atlas: &mut Atlas,
    label: &str,
    exponents: &[f64],
    prepare: impl Fn() -> (P, Arc<Ellipsoid>),
    project: fn(&P, &GeodeticPosition, &mut Context) -> hyperspatial::Result<ProjectedPosition<P>>,
) {
    atlas.sweep(
        label,
        exponents,
        |k, _| {
            let (projection, surface) = prepare();
            (projection, near_pole(surface, pow2_neg(k as u32), 10))
        },
        |(projection, point)| measured_projection(project(projection, point, &mut context())),
    );
}

// ---------------------------------------------------------------------- UTM

/// Sample the declared UTM coverage or the specified zone, exception and boundary fixtures.
fn utm_position(kind: &str, sphere: &Arc<Ellipsoid>, rng: &mut Rng) -> GeodeticPosition {
    let (latitude, longitude): (Real, Real) = match kind {
        "uniform" => (
            frac(rng.range(-799_999, 839_999), 10_000),
            frac(rng.range(-1_800_000, 1_799_999), 10_000),
        ),
        // Norway (56°-64°N, 3°-12°E) and Svalbard (72°-84°N, 0°-42°E).
        "Norway/Svalbard" => {
            if rng.coin() {
                (
                    frac(rng.range(560_000, 639_999), 10_000),
                    frac(rng.range(30_000, 119_999), 10_000),
                )
            } else {
                (
                    frac(rng.range(720_000, 839_999), 10_000),
                    frac(rng.range(0, 419_999), 10_000),
                )
            }
        }
        "on zone boundaries" => (int(rng.range(-79, 83)), int(6 * rng.range(-30, 29))),
        "near boundaries (2^-40°)" => {
            let offset = pow2_neg(40) * int(if rng.coin() { 1 } else { -1 });
            (
                int(8 * rng.range(-9, 9)) + offset.clone(),
                int(6 * rng.range(-29, 29)) + offset,
            )
        }
        other => unreachable!("unknown UTM kind {other}"),
    };
    let mut c = context();
    GeodeticPosition::new(
        Latitude::new(Angle::degrees(latitude), &mut c).expect("latitude in range"),
        Longitude::unrolled(Angle::degrees(longitude)),
        Length::metres(Real::zero()),
        sphere.clone(),
        reference(),
        provenance(),
        &mut c,
    )
    .expect("valid geodetic input")
}

/// Register the geodesy, local-frame, projection and UTM workloads and emit the selected atlas.
fn main() {
    let mut atlas = Atlas::from_args("hyperspatial");
    let counts = powers_of_two(0, 10);
    let small_counts = powers_of_two(0, 8);

    // ---------------------------------------------------------- geodesy

    atlas.operation(
        "geodesy",
        "geodetic to ECEF",
        "point count",
        "Atomic WGS84 geodetic-to-ECEF batch of random terrestrial positions, displayed as f64.",
    );
    for kind in ANGLE_KINDS {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| geodetics(kind, n as usize, 179.0, &surface("WGS84"), rng),
            |positions| {
                Shaped::new(
                    forced(
                        geodetic_to_ecef_batch(positions, &mut context()),
                        |p: &EcefPosition| shown_point(p.coordinates()),
                    ),
                    ecef_shape,
                )
            },
        );
    }

    let cartesian_kinds = [
        ("integer metres", "WGS84"),
        ("binary64 metres", "WGS84"),
        ("forward-converted coordinates", "WGS84"),
        ("integer metres, prolate", "prolate"),
    ];
    atlas.operation(
        "geodesy",
        "ECEF to geodetic",
        "point count",
        "Atomic closest-point inverse batch (Vermeille/Karney) of random near-surface points, displayed as f64.",
    );
    for (kind, shape) in cartesian_kinds {
        atlas.sweep(
            kind,
            &small_counts,
            |n, rng| {
                let s = surface(shape);
                let points: Vec<EcefPosition> =
                    (0..n as usize).map(|_| cartesian(kind, &s, rng)).collect();
                (points, s)
            },
            |(points, s)| {
                Shaped::new(
                    forced(
                        ecef_to_geodetic_batch(
                            points,
                            s.clone(),
                            PoleMeridian::Reject,
                            &mut context(),
                        ),
                        shown_geodetic,
                    ),
                    geodetic_shape,
                )
            },
        );
    }

    let ks: Vec<f64> = (0..=128).step_by(8).map(f64::from).collect();
    atlas.operation(
        "geodesy",
        "ECEF to geodetic near degeneracy",
        "displacement exponent k (epsilon = 2^-k m)",
        "Closest-point inverse near WGS84 degeneracies. Distance is epsilon from the polar axis or disk interior, sqrt(3) times epsilon from the centre, and sqrt(2) times epsilon from the disk rim.",
    );
    for kind in [
        "near polar axis",
        "near medial disk",
        "near centre",
        "near medial disk rim",
    ] {
        atlas.sweep(
            kind,
            &ks,
            |k, _| {
                let s = surface("WGS84");
                let point = inverse_fixture(kind, &s, pow2_neg(k as u32));
                (ecef(point), s)
            },
            |(point, s)| {
                measured_geodetic(point.to_geodetic_closest(
                    s.clone(),
                    PoleMeridian::Reject,
                    &mut context(),
                ))
            },
        );
    }

    let bits = powers_of_two(0, 10);
    let fraction = |kind: &str, b: u32, rng: &mut Rng| {
        let s = surface("WGS84");
        let base = cartesian("integer metres", &s, rng);
        let p = base.coordinates();
        let part = |rng: &mut Rng| coordinate_fraction(kind, b, rng);
        let point = ecef(Point3::new(
            p.x.clone() + part(rng),
            p.y.clone() + part(rng),
            p.z.clone() + part(rng),
        ));
        (point, s)
    };
    let invert_fraction = |(point, surface): &(EcefPosition, Arc<Ellipsoid>)| {
        measured_geodetic(point.to_geodetic_closest(
            surface.clone(),
            PoleMeridian::Reject,
            &mut context(),
        ))
    };
    atlas.operation(
        "geodesy",
        "ECEF to geodetic by coordinate bits",
        "fraction numerator bits",
        "Closest-point inverse of one WGS84 point whose coordinates are integer metres plus a reduced fraction with b-bit numerator and denominator 2^b or an odd (b+1)-bit denominator.",
    );
    for kind in ["dyadic", "rational"] {
        atlas.sweep(
            kind,
            &bits,
            |b, rng| fraction(kind, b as u32, rng),
            invert_fraction,
        );
    }
    atlas.fuzz(
        "mixed",
        &powers_of_two(0, 8),
        |m, rng| {
            let kind = if rng.coin() { "dyadic" } else { "rational" };
            let b = rng.range(1, m as i64) as u32;
            fraction(kind, b, rng)
        },
        invert_fraction,
    );

    // ----------------------------------------------------------- local

    let anchor = |kind: &str, rng: &mut Rng| -> LocalFrame {
        let s = surface("WGS84");
        let origin = geodetic(kind, 179.0, &s, rng);
        LocalFrame::new(&origin, LocalAxes::Enu, &mut context()).expect("valid anchor")
    };
    let near = |frame: &LocalFrame, rng: &mut Rng| -> EcefPosition {
        let o = frame.origin().coordinates();
        let step = |rng: &mut Rng| int(rng.range(-50_000, 50_000));
        ecef(Point3::new(
            o.x.clone() + step(rng),
            o.y.clone() + step(rng),
            o.z.clone() + step(rng),
        ))
    };
    atlas.operation(
        "local",
        "ECEF to local (ENU)",
        "point count",
        "Translate each ECEF point relative to the anchor and rotate into ENU. Each Cartesian displacement component is within 50 km. Display each exact position as f64.",
    );
    for kind in ANGLE_KINDS {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let frame = anchor(kind, rng);
                let points: Vec<EcefPosition> =
                    (0..n as usize).map(|_| near(&frame, rng)).collect();
                (frame, points)
            },
            |(frame, points)| local_positions(frame, points),
        );
    }
    let digits: Vec<f64> = (0..=16).step_by(2).map(f64::from).collect();
    atlas.grid(
        "decimal-degree anchor",
        ("anchor decimal digits", &digits),
        ("point fraction bits", &powers_of_two(0, 8)),
        |d, b, rng| {
            let scale = 10i64.pow(d as u32);
            let s = surface("WGS84");
            let latitude = frac(rng.range(-85 * scale, 85 * scale), scale as u64);
            let longitude = frac(rng.range(-179 * scale, 179 * scale), scale as u64);
            let mut c = context();
            let origin = GeodeticPosition::new(
                Latitude::new(Angle::degrees(latitude), &mut c).expect("latitude in range"),
                Longitude::unrolled(Angle::degrees(longitude)),
                Length::metres(int(100)),
                s,
                reference(),
                provenance(),
                &mut c,
            )
            .expect("valid anchor");
            let frame = LocalFrame::new(&origin, LocalAxes::Enu, &mut c).expect("valid anchor");
            let o = frame.origin().coordinates().clone();
            let part = |rng: &mut Rng| -> Real {
                int(rng.range(-50_000, 50_000)) + coordinate_fraction("dyadic", b as u32, rng)
            };
            let point = ecef(Point3::new(
                o.x + part(rng),
                o.y + part(rng),
                o.z + part(rng),
            ));
            (frame, point)
        },
        |(frame, point)| local_positions(frame, std::slice::from_ref(point)),
    );

    atlas.operation(
        "local",
        "ECEF/local round trips",
        "round trips",
        "Chain n ECEF->ENU->ECEF round trips through one anchor and display the final point. Each trip deepens the retained evidence receipt by two levels after the first trip. The evidence depth limit is 128 and the atlas time ceiling may stop the sweep earlier.",
    );
    for kind in ["7-decimal degrees", "binary64 radians"] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 7),
            |n, rng| {
                let frame = anchor(kind, rng);
                let point = near(&frame, rng);
                (frame, point, n as usize)
            },
            |(frame, point, n)| {
                let mut c = context();
                let mut current = point.clone();
                let chained = (|| {
                    for _ in 0..*n {
                        let local = frame.to_local_position(&current, &mut c)?;
                        current = frame.to_ecef_position(&local, &mut c)?;
                    }
                    Ok(current)
                })();
                Shaped::new(
                    forced_one(chained, |p: &EcefPosition| shown_point(p.coordinates())),
                    one_ecef_shape,
                )
            },
        );
    }

    // ------------------------------------------------------- projection

    atlas.operation(
        "projection",
        "spherical Mercator forward",
        "point count",
        "Atomic Web (pseudo-)Mercator projection batch, displayed as f64.",
    );
    for kind in ANGLE_KINDS {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let projection = web_mercator();
                let points = geodetics(kind, n as usize, 179.0, projection.ellipsoid(), rng);
                (projection, points)
            },
            |(projection, points)| {
                Shaped::new(
                    forced(
                        projection.project_batch(points, &mut context()),
                        |p: &ProjectedPosition<SphericalMercator>| shown_point(p.coordinates()),
                    ),
                    projected_shape,
                )
            },
        );
    }

    let inverse_kinds = [
        "integer metres",
        "binary64 metres",
        "forward-converted coordinates",
    ];
    atlas.operation(
        "projection",
        "spherical Mercator inverse",
        "point count",
        "Atomic Web (pseudo-)Mercator inverse batch of fresh projected inputs (no retained forward source), displayed as f64.",
    );
    for kind in inverse_kinds {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let projection = web_mercator();
                let mut c = context();
                let points: Vec<ProjectedPosition<SphericalMercator>> = (0..n as usize)
                    .map(|_| {
                        let xyz = projected_coordinates(
                            kind,
                            2.0e7,
                            2.0e7,
                            |g| {
                                projection
                                    .project(g, &mut context())
                                    .expect("forward")
                                    .coordinates()
                                    .clone()
                            },
                            projection.ellipsoid(),
                            179.0,
                            rng,
                        );
                        projection
                            .position(xyz, provenance(), &mut c)
                            .expect("projected input")
                    })
                    .collect();
                (projection, points)
            },
            |(projection, points)| {
                Shaped::new(
                    forced(
                        projection.unproject_batch(points, &mut context()),
                        shown_geodetic,
                    ),
                    geodetic_shape,
                )
            },
        );
    }

    atlas.operation(
        "projection",
        "ellipsoidal Mercator forward",
        "point count",
        "Atomic ellipsoidal Mercator projection batch of 7-decimal-degree positions on each surface, displayed as f64.",
    );
    for kind in ["WGS84", "sphere", "prolate"] {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let projection = ellipsoidal_mercator(kind);
                let points = geodetics(
                    "7-decimal degrees",
                    n as usize,
                    179.0,
                    projection.ellipsoid(),
                    rng,
                );
                (projection, points)
            },
            |(projection, points)| {
                Shaped::new(
                    forced(
                        projection.project_batch(points, &mut context()),
                        |p: &ProjectedPosition<EllipsoidalMercator>| shown_point(p.coordinates()),
                    ),
                    projected_shape,
                )
            },
        );
    }

    let ellipsoidal_inverse = |kind: &str, surface_kind: &str, n: usize, rng: &mut Rng| {
        let projection = ellipsoidal_mercator(surface_kind);
        let mut c = context();
        let points: Vec<ProjectedPosition<EllipsoidalMercator>> = (0..n)
            .map(|_| {
                let xyz = projected_coordinates(
                    kind,
                    2.0e7,
                    2.0e7,
                    |g| {
                        projection
                            .project(g, &mut context())
                            .expect("forward")
                            .coordinates()
                            .clone()
                    },
                    projection.ellipsoid(),
                    179.0,
                    rng,
                );
                projection
                    .position(xyz, provenance(), &mut c)
                    .expect("projected input")
            })
            .collect();
        (projection, points)
    };
    atlas.operation(
        "projection",
        "ellipsoidal Mercator inverse",
        "point count",
        "Atomic ellipsoidal Mercator inverse batch of fresh projected inputs: the native inverse isometric latitude, displayed as f64.",
    );
    for (kind, surface_kind) in [
        ("integer metres", "WGS84"),
        ("forward-converted coordinates", "WGS84"),
        ("integer metres, sphere", "sphere"),
        ("integer metres, prolate", "prolate"),
    ] {
        atlas.sweep(
            kind,
            &small_counts,
            |n, rng| ellipsoidal_inverse(kind, surface_kind, n as usize, rng),
            |(projection, points)| {
                Shaped::new(
                    forced(
                        projection.unproject_batch(points, &mut context()),
                        shown_geodetic,
                    ),
                    geodetic_shape,
                )
            },
        );
    }

    let pole_ks: Vec<f64> = (0..=96).step_by(8).map(f64::from).collect();
    atlas.operation(
        "projection",
        "Mercator near pole",
        "gap exponent k (2^-k rad)",
        "Project one position at latitude pi/2 - 2^-k in a prepared chart and display the result. The seeded samples perturb the angular gap.",
    );
    pole_sweep(
        &mut atlas,
        "spherical",
        &pole_ks,
        || {
            let projection = web_mercator();
            let surface = projection.ellipsoid().clone();
            (projection, surface)
        },
        SphericalMercator::project,
    );
    for (kind, label) in [
        ("WGS84", "ellipsoidal WGS84"),
        ("prolate", "ellipsoidal prolate"),
    ] {
        pole_sweep(
            &mut atlas,
            label,
            &pole_ks,
            || {
                let projection = ellipsoidal_mercator(kind);
                let surface = projection.ellipsoid().clone();
                (projection, surface)
            },
            EllipsoidalMercator::project,
        );
    }
    atlas.fuzz(
        "spherical",
        &pole_ks,
        |k, rng| {
            let k = (k as i64 + rng.range(-4, 4)).max(0) as u32;
            let gap = pow2_neg(k) + pow2_neg(k + 8) * int(rng.range(0, 255));
            let projection = web_mercator();
            let position = near_pole(projection.ellipsoid().clone(), gap, rng.range(-179, 179));
            (position, projection)
        },
        |(position, projection)| measured_projection(projection.project(position, &mut context())),
    );

    let northing_ks: Vec<f64> = (0..=64).step_by(4).map(f64::from).collect();
    atlas.operation(
        "projection",
        "ellipsoidal Mercator inverse by northing",
        "northing exponent k (2^k m)",
        "Invert one fresh ellipsoidal Mercator point with northing 2^k m: latitudes approach the pole doubly exponentially, and the inverse keeps an exact open-latitude proof.",
    );
    for kind in ["WGS84", "sphere", "prolate"] {
        atlas.sweep(
            kind,
            &northing_ks,
            |k, _| {
                let projection = ellipsoidal_mercator(kind);
                let point = projection
                    .position(
                        Point3::new(int(1_000_000), pow2(k as u32), int(100)),
                        provenance(),
                        &mut context(),
                    )
                    .expect("projected input");
                (projection, point)
            },
            |(projection, point)| measured_geodetic(projection.unproject(point, &mut context())),
        );
    }

    atlas.operation(
        "projection",
        "transverse Mercator forward",
        "point count",
        "Atomic spherical transverse Mercator projection batch within ±80° of the central meridian, displayed as f64.",
    );
    for kind in ANGLE_KINDS {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let projection = transverse();
                let points = geodetics(kind, n as usize, 80.0, projection.ellipsoid(), rng);
                (projection, points)
            },
            |(projection, points)| {
                Shaped::new(
                    forced(
                        projection.project_batch(points, &mut context()),
                        |p: &ProjectedPosition<SphericalTransverseMercator>| {
                            shown_point(p.coordinates())
                        },
                    ),
                    projected_shape,
                )
            },
        );
    }

    atlas.operation(
        "projection",
        "transverse Mercator inverse",
        "point count",
        "Atomic spherical transverse Mercator inverse batch of fresh projected inputs, displayed as f64.",
    );
    for kind in inverse_kinds {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let projection = transverse();
                let mut c = context();
                // Northings stay inside the closed strip |y| <= pi R / 2.
                let points: Vec<ProjectedPosition<SphericalTransverseMercator>> = (0..n as usize)
                    .map(|_| {
                        let xyz = projected_coordinates(
                            kind,
                            1.5e7,
                            0.95 * PI / 2.0 * A,
                            |g| {
                                projection
                                    .project(g, &mut context())
                                    .expect("forward")
                                    .coordinates()
                                    .clone()
                            },
                            projection.ellipsoid(),
                            80.0,
                            rng,
                        );
                        projection
                            .position(xyz, provenance(), &mut c)
                            .expect("projected input")
                    })
                    .collect();
                (projection, points)
            },
            |(projection, points)| {
                Shaped::new(
                    forced(
                        projection.unproject_batch(points, PoleMeridian::Reject, &mut context()),
                        shown_geodetic,
                    ),
                    geodetic_shape,
                )
            },
        );
    }

    atlas.operation(
        "projection",
        "transverse Mercator near chart edge",
        "gap exponent k (2^-k rad)",
        "Project one position at longitude difference pi/2 - 2^-k from the central meridian: on the equator this approaches the singular edge, where easting grows like k.",
    );
    for (kind, latitude) in [("equator", 0), ("latitude 30°", 30), ("latitude 89°", 89)] {
        atlas.sweep(
            kind,
            &pole_ks,
            |k, _| {
                let projection = transverse();
                let mut c = context();
                let longitude = (Real::pi() / int(2)).expect("nonzero") - pow2_neg(k as u32);
                let position = GeodeticPosition::new(
                    Latitude::new(Angle::degrees(int(latitude)), &mut c).expect("in range"),
                    Longitude::unrolled(Angle::radians(longitude)),
                    Length::metres(int(100)),
                    projection.ellipsoid().clone(),
                    reference(),
                    provenance(),
                    &mut c,
                )
                .expect("valid position");
                (projection, position)
            },
            |(projection, position)| {
                measured_projection(projection.project(position, &mut context()))
            },
        );
    }

    atlas.operation(
        "utm",
        "UTM zone selection",
        "point count",
        "Atomic UTM zone and hemisphere selection batch, including the Norway/Svalbard exceptions, exact zone and band boundaries and points 2^-40° from them.",
    );
    for kind in [
        "uniform",
        "Norway/Svalbard",
        "on zone boundaries",
        "near boundaries (2^-40°)",
    ] {
        atlas.sweep(
            kind,
            &counts,
            |n, rng| {
                let s = surface("sphere");
                (0..n as usize)
                    .map(|_| utm_position(kind, &s, rng))
                    .collect::<Vec<_>>()
            },
            |positions| {
                Shaped::new(
                    UtmSelection::select_batch(positions, &mut context())
                        .map_err(|e| e.to_string()),
                    utm_shape,
                )
            },
        );
    }

    atlas.finish();
}

#[cfg(test)]
/// Regression tests for the exact input families and measured output carriers.
mod tests {
    use super::*;
    use perf_atlas::Outcome;

    /// Each fractional offset is proper and has the advertised reduced width, including after translation.
    #[test]
    fn fractions_keep_their_precision_at_integer_origins() {
        let mut rng = Rng::new(194);
        for bits in [1, 2, 3, 16, 63, 64, 128, 256, 1024] {
            for kind in ["dyadic", "rational"] {
                for _ in 0..8 {
                    let part = coordinate_fraction(kind, bits, &mut rng);
                    let q = part.exact_rational_normal_form().unwrap();
                    assert_eq!(q.numerator().bits(), u64::from(bits));
                    assert!(q.numerator() < q.denominator());
                    assert_eq!(q.denominator().bits(), u64::from(bits) + 1);
                    if kind == "dyadic" {
                        assert_eq!(q.denominator().trailing_zeros(), Some(u64::from(bits)));
                    } else {
                        assert!(q.denominator().bit(0));
                    }
                    let translated = (int(-6_378_137) + Real::new(q.clone()))
                        .exact_rational_normal_form()
                        .unwrap();
                    assert_eq!(translated.denominator(), q.denominator());
                }
            }
        }
    }
    /// At latitude and longitude zero, ENU permutes XYZ displacements to YZX.
    /// A bad second frame fails the batch and leaves its diagnostic available to the harness.
    #[test]
    fn local_measurement_retains_positions_anchor_source_and_failure() {
        let s = surface("WGS84");
        let origin = geodetic_at("whole degrees", 0.0, 0.0, 0.0, &s, &mut Rng::new(1));
        let frame = LocalFrame::new(&origin, LocalAxes::Enu, &mut context()).unwrap();
        let xyz = Point3::new(int(6_378_140), int(-7), int(11));
        let source = ecef(xyz.clone());
        let measured = local_positions(&frame, std::slice::from_ref(&source));
        let values = measured.value.as_ref().unwrap();
        assert_eq!(values.len(), 1);
        let local = &values[0];
        assert_eq!(*local.coordinates(), Point3::new(int(-7), int(11), int(3)));
        assert!(local.frame().same_anchor(&frame));
        assert_eq!(local.source_ecef().unwrap().coordinates(), &xyz);
        assert_eq!(local.receipt().parents().len(), 2);
        assert_eq!(measured.shape().unwrap().bits, 5);
        let foreign = EcefPosition::new(
            xyz,
            ReferenceFrame::fixed("foreign").unwrap(),
            provenance(),
            &mut context(),
        )
        .unwrap();
        let failed = local_positions(&frame, &[source, foreign]);
        assert!(!failed.succeeded());
        assert_eq!(
            failed.value.as_ref().unwrap_err(),
            &hyperspatial::Error::ReferenceMismatch.to_string()
        );
        assert_eq!(failed.shape(), None);
    }

    /// Forward and inverse measurements preserve the exact point, selected chart and ingress evidence.
    #[test]
    fn near_pole_keeps_exact_gap_projection_and_height() {
        let projection = web_mercator();
        let gap = pow2_neg(96);
        let p = near_pole(projection.ellipsoid().clone(), gap.clone(), 0);
        let half_pi = (Real::pi() / int(2)).unwrap();
        assert_eq!(p.latitude().angle().as_radians(), &(half_pi - gap));
        let projected = measured_projection(projection.project(&p, &mut context()));
        assert!(projected.shape().is_some());
        let out = projected.value.unwrap();
        assert!(projection.same_definition(out.projection()));
        assert!(out.source_geodetic().is_some());
        assert_eq!(out.coordinates().x, Real::zero());
        assert_eq!(out.coordinates().z, int(100));
        let inverse = measured_geodetic(projection.unproject(&out, &mut context()));
        assert!(inverse.shape().is_some());
        let g = inverse.value.unwrap();
        assert_eq!(
            g.latitude().angle().as_radians(),
            p.latitude().angle().as_radians()
        );
        assert_eq!(g.height().as_metres(), &int(100));
        let foreign = geodetic_at(
            "whole degrees",
            0.0,
            0.0,
            0.0,
            &surface("prolate"),
            &mut Rng::new(1),
        );
        let failed = measured_projection(projection.project(&foreign, &mut context()));
        assert!(!failed.succeeded());
        assert_eq!(
            failed.value.as_ref().unwrap_err(),
            &hyperspatial::Error::EllipsoidMismatch.to_string()
        );
        assert_eq!(failed.shape(), None);
    }
    /// Check squared distances against the four selected degenerate loci at sub-binary64 scale.
    #[test]
    fn inverse_fixture_distances_follow_the_displaced_axes() {
        let s = surface("WGS84");
        let eps = pow2_neg(128);
        let a = s.equatorial_radius().as_metres();
        let b = s.polar_radius().as_metres();
        let rim = (a - b) * ((a + b) / a).unwrap();
        for (kind, origin, count) in [
            (
                "near polar axis",
                Point3::new(int(0), int(0), b + int(1000)),
                1,
            ),
            (
                "near medial disk",
                Point3::new((&rim / int(2)).unwrap(), int(0), int(0)),
                1,
            ),
            ("near centre", Point3::new(int(0), int(0), int(0)), 3),
            ("near medial disk rim", Point3::new(rim, int(0), int(0)), 2),
        ] {
            let delta = inverse_fixture(kind, &s, eps.clone()) - origin;
            assert_eq!(delta.dot(&delta), int(count) * pow2_neg(256));
        }
        let centre = ecef(Point3::new(int(0), int(0), int(0)));
        let rejected =
            measured_geodetic(centre.to_geodetic_closest(s, PoleMeridian::Reject, &mut context()));
        assert_eq!(
            rejected.value.as_ref().unwrap_err(),
            &hyperspatial::Error::AmbiguousInverse("ellipsoid centre").to_string()
        );
        assert_eq!(rejected.shape(), None);
    }
}
