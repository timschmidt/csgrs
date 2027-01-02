# Hyperspatial

Hyperspatial converts geodetic positions to Earth-centred, Earth-fixed (ECEF)
coordinates, prepares anchored local frames and projects points onto maps.
The crate is unpublished. Use Rust 1.95 or newer and a path dependency on a
CSGRS checkout.

```sh
cargo add hyperspatial --path /path/to/csgrs/crates/hyperspatial
```

| Operation | Contract |
| --- | --- |
| Geodetic ↔ ECEF | Positive spherical, oblate or prolate axes. The inverse selects the closest surface point. |
| Local ENU and NED | East–north–up or north–east–down in one prepared frame. Vectors rotate without translation. |
| Spherical and ellipsoidal Mercator | Explicit longitude policy and unchanged ellipsoidal height. Both poles are singular. |
| Spherical transverse Mercator | A spherical chart with explicit pole conventions and two singular equatorial edges. |
| UTM selection | Angular zone and hemisphere only. Ellipsoidal UTM projection remains open. |

Hyperreal supplies the `Real` scalars, Hyperlattice stores points and vectors,
and Hyperlimit decides comparisons under the policy chosen in `Context`.
Spatial results retain their frame or chart and a `Receipt`. Arithmetic certainty
applies to the represented model. Inspect `InputProvenance` separately for
measurement accuracy. Datum changes, epoch propagation,
geodesics, spatial serialization and astronomical transformations remain
planned. Raw Cartesian input needs an explicit `InputProvenance`.

## From a station to a local frame

The equator at Greenwich on the WGS84 reference ellipsoid gives a simple
check of the forward and inverse equations. `Receipt::parents()` returns
ordered immediate inputs. `Receipt::ancestry()` visits a shared observation
once even when both the station and its local frame retain it.

```rust
use std::sync::Arc;
use hyperspatial::*;

let mut context = Context::new(PredicatePolicy::STRICT, Limits::default());
let surface = Arc::new(Ellipsoid::wgs84(&mut context)?);
let origin = GeodeticPosition::new(
    Latitude::new(Angle::degrees(Real::zero()), &mut context)?,
    Longitude::unrolled(Angle::degrees(Real::zero())),
    Length::metres(Real::zero()),
    surface,
    ReferenceFrame::fixed("example:static-earth")?,
    InputProvenance::new("mathematical example", InputAccuracy::ExactModel),
    &mut context,
)?;
let ecef = origin.to_ecef(&mut context)?;
assert_eq!(ecef.coordinates().x, Real::from(6_378_137));
let local = LocalFrame::new(&origin, LocalAxes::Enu, &mut context)?;
let zero = local.to_local_position(&ecef, &mut context)?;
assert_eq!(zero.coordinates().x, Real::zero());
assert_eq!(zero.receipt().certainty(), Certainty::Exact);
// The frame and the Cartesian point both lead back to the same observation.
let observations = zero.receipt().ancestry().filter_map(Receipt::input);
assert_eq!(observations.filter(|p| p.source() == "mathematical example").count(), 1);
let inverse = ecef.to_geodetic_closest(
    origin.ellipsoid().clone(), PoleMeridian::Reject, &mut context,
)?;
assert_eq!(inverse.height().as_metres(), &Real::zero());
assert!(matches!(inverse.source(), GeodeticSource::EcefClosest { .. }));
let projection = SphericalMercator::web_mercator(
    origin.reference().clone(), LongitudePolicy::WrapSigned, &mut context,
)?;
let projected = projection.project(&origin, &mut context)?;
let geographic = projection.unproject(&projected, &mut context)?;
assert_eq!(geographic.height().as_metres(), &Real::zero());

// The native inverse scalar and ellipsoidal Mercator share the exact equation.
// For b/a=3/5 and sin(phi)=3/5, psi=ln(2)-(4/5)*atanh(12/25).
let ratio = (Real::from(3) / Real::from(5))?;
let psi = Real::from(2).ln()? - (Real::from(4) / Real::from(5))?
    * (Real::from(12) / Real::from(25))?.atanh()?;
let phi = psi.inverse_isometric_latitude(&ratio)?;
let latitude = Latitude::new(Angle::radians(phi.clone()), &mut context)?;
let tolerance: Real = "1e-30".parse()?;
let tolerance = tolerance.exact_rational().unwrap();
let [lo, hi] = (phi.sin() - ratio).certified_rational_interval(-128).unwrap();
assert!(lo >= -tolerance.clone() && hi <= tolerance);
let oblate = Arc::new(Ellipsoid::from_axes(
    Length::metres(5.into()), Length::metres(3.into()), &mut context,
)?);
let recovered = GeodeticPosition::new(
    latitude, origin.longitude().clone(), Length::metres(Real::zero()), oblate,
    origin.reference().clone(),
    InputProvenance::new("inverse equation example", InputAccuracy::ExactModel), &mut context,
)?;
let ellipsoidal = EllipsoidalMercator::new(
    recovered.ellipsoid().clone(), recovered.reference().clone(),
    MercatorParameters::greenwich(LongitudePolicy::Unrolled), &mut context,
)?;
let projected = ellipsoidal.project(&recovered, &mut context)?;
// Fresh projected ingress exercises the inverse rather than source replay.
let fresh = ellipsoidal.position(
    projected.coordinates().clone(),
    InputProvenance::new("exact projection example", InputAccuracy::ExactModel), &mut context,
)?;
let recovered = ellipsoidal.unproject(&fresh, &mut context)?;
let recovered_ecef = recovered.to_ecef(&mut context)?;
let recovered_frame = LocalFrame::new(&recovered, LocalAxes::Enu, &mut context)?;
assert_eq!(recovered_frame.to_local_position(&recovered_ecef, &mut context)?
    .receipt().certainty(), Certainty::Exact);
# Ok::<(), hyperspatial::Error>(())
```

## Coordinate domains and identity

`ReferenceFrame::fixed` supplies a caller-defined name for a static model.
`ReferenceFrame::at_julian_year` adds an epoch in TT Julian years.
Names and epoch presence must match. A supplied epoch must compare equal
under the current policy. A frame name does not select a registry operation.

Latitude validation uses the context policy. Longitude wrapping is opt-in.
An unrolled pole longitude determines the local meridian. Local
coordinates belong to a particular prepared anchor; cloning a frame preserves
that identity. Moving to a different anchor requires conversion through ECEF.
Vector transforms rotate without the position origin translation.

The ECEF inverse selects the closest surface point, including ordinary
negative heights. It reports ambiguity at the centre, on the oblate equatorial
medial disk and on the prolate axial medial segment. Their unique cusp endpoints
remain supported. At a pole, `PoleMeridian::Use(longitude)` explicitly chooses
the meridian for subsequent local frames; `Reject` returns a typed ambiguity.
Forward and inverse batch APIs return complete output or an error.

## Mercator longitude and the seam

`SphericalMercator` uses the source ellipsoid's equatorial radius and preserves
ellipsoidal height. Its parameters include scale, central meridian and false
origin. Longitude policy explicitly preserves turns, rejects outside the
principal strip, or wraps relative to the central meridian. Poles return a
typed singularity. Web tile clipping is a separate operation.
Prepared projections retain their identity, model, source coordinates and
certainty through inversion.

Let `E0` be the false easting, `a` the equatorial radius and `k` the positive
scale. Both strip policies accept projected eastings in
`[E0 − akπ, E0 + akπ)`. `WrapSigned` wraps the forward longitude relative
to the central meridian. It never wraps a freshly imported easting.
`RejectOutsidePrincipal` checks the forward longitude in the same relative
strip. `Unrolled` preserves turns. The inverse returns the longitude in the
chosen chart, so a shifted chart can return a longitude outside `[-π, π)`.

An exact seam can be hard to recognize after subtracting an offset and
dividing by a symbolic scale. The inverse checks the angular bound first,
then tries the equivalent physical bound if needed. Only a certified equality
can replace the computed quotient with the exact western endpoint. If both
comparisons remain unresolved, the strict policy returns `Error::Unknown`.
The approximate policy permits a terminal estimate on the angular comparison.
The receipt retains any estimate consumed. No estimate replaces the quotient.

```rust
use hyperspatial::*;
use std::sync::Arc;

let mut ctx = Context::new(PredicatePolicy::STRICT, Limits::default());
let surface = Arc::new(Ellipsoid::wgs84(&mut ctx)?);
let frame = ReferenceFrame::fixed("example:static-earth")?;
let mut params = MercatorParameters::greenwich(LongitudePolicy::WrapSigned);
params.scale = Real::pi() * Real::pi() * Real::e();
params.false_easting = Length::metres(100.into());
let chart = EllipsoidalMercator::new(surface.clone(), frame.clone(), params, &mut ctx)?;
let station = GeodeticPosition::new(
    Latitude::new(Angle::degrees(0.into()), &mut ctx)?,
    Longitude::unrolled(Angle::degrees(180.into())),
    Length::metres(0.into()), surface, frame,
    InputProvenance::new("east seam", InputAccuracy::ExactModel), &mut ctx,
)?;
let point = chart.project(&station, &mut ctx)?;
let inverse = chart.unproject(&point, &mut ctx)?;
assert_eq!(inverse.longitude().angle().as_radians(), &(-Real::pi()));
assert_eq!(inverse.receipt().certainty(), Certainty::Exact);
let signed = inverse.longitude().wrap_signed(&mut ctx)?;
assert!(signed.receipt().unwrap().ancestry()
    .filter_map(Receipt::input).any(|input| input.source() == "east seam"));
assert_eq!(chart.project(&inverse, &mut ctx)?.coordinates(), point.coordinates());
# Ok::<(), hyperspatial::Error>(())
```

`EllipsoidalMercator` uses both axes and supports oblate, spherical and prolate
surfaces. Its inverse retains an exact refinable equation and an open-latitude
proof, including for very large finite northings. Cloning the `Latitude` retains
that relation; extracting its scalar and reconstructing it requires new domain
validation. A relation is reused only for the same represented axis ratio.
`Angle` and `Length` equality follows `Real` structural equality. Use native
certified scalar comparisons when mathematical equality of different expressions
is required.

## Spherical transverse chart and UTM selection

`SphericalTransverseMercator` prepares a genuine sphere. Its chart includes
both poles for any explicitly supplied longitude. Away from the poles,
longitude differences up to ±90° are allowed except at the two singular
equatorial edges. Inversion at a geographic pole requires `PoleMeridian::Use`.
For large finite eastings the inverse uses scaled exponential forms. It
retains a joint latitude and longitude relation for exact reprojection.
Changing the latitude or central meridian invalidates reuse of that relation.
Longitudes from the ECEF and Mercator inverses carry their source qualification
and numerical certainty in `Longitude::receipt`. Cloning the longitude into
a new position, projection definition or pole convention preserves that history.
For a longitude in `[-π, π)`, call `longitude.wrap_signed(&mut context)?`.
This keeps the receipt even when removing full turns. Copying only the
angle into a new longitude starts a fresh input without that evidence.

`UtmSelection` classifies canonical angles in longitude [-180°,180°), latitude
[-80°,84°), including Norway/Svalbard exceptions. It retains the original
position and decisions. Its parameter set and the central meridian taken from
that set both carry the selection receipt. Use the selection to
inspect grid parameters. Ellipsoidal UTM coordinates remain planned.

```rust
use hyperspatial::*;
let mut context = Context::new(PredicatePolicy::STRICT, Limits::default());
let chart = SphericalTransverseMercator::new(
    Length::metres(5.into()), ReferenceFrame::fixed("example:sphere")?,
    TransverseMercatorParameters::greenwich(TransverseLongitudePolicy::RejectOutsideChart),
    &mut context,
)?;
let source = GeodeticPosition::new(
    Latitude::new(Angle::degrees(30.into()), &mut context)?,
    Longitude::unrolled(Angle::degrees(2.into())), Length::metres(0.into()),
    chart.ellipsoid().clone(), chart.reference().clone(),
    InputProvenance::new("spherical example", InputAccuracy::ExactModel), &mut context,
)?;
let point = chart.project(&source, &mut context)?;
let fresh = chart.position(point.coordinates().clone(),
    InputProvenance::new("exact chart coordinates", InputAccuracy::ExactModel), &mut context)?;
let inverse = chart.unproject(&fresh, PoleMeridian::Reject, &mut context)?;
assert_ne!(inverse.receipt().certainty(), Certainty::Approximate);
let zone = UtmSelection::select(&source, &mut context)?;
assert_eq!(zone.zone().number(), 31);
assert_eq!(zone.hemisphere(), Hemisphere::North);
assert!(zone.parameters()?.receipt().is_some());
# Ok::<(), hyperspatial::Error>(())
```

## Failure and resource limits

An operation can return `Error::Unknown` with its claim and predicate stage,
a scalar failure, a domain or identity error, or a specific ambiguity or
singularity. `Limits` caps checkpoints, batch length and receipt depth.
A comparison charges a checkpoint before and after the predicate, including
each additional seam proof. `steps_used()` includes work before failure.
A batch publishes only after its last checkpoint. Cancellation is cooperative.
These limits do not bound scalar heap bytes or wall time. Existing results
can be used with a fresh context.

## Scalar building blocks for rectification

The native elliptic primitives also support scalar calculations on an
ellipsoid. For example, its meridian quadrant length is
`b * E_complete(1-a²/b²)`. Here the argument is the parameter (squared modulus),
which is negative for an oblate ellipsoid in this formula:

```rust
use hyperspatial::*;
let mut context = Context::new(PredicatePolicy::STRICT, Limits::default());
let ellipsoid = Ellipsoid::wgs84(&mut context)?;
let a = ellipsoid.equatorial_radius().as_metres();
let b = ellipsoid.polar_radius().as_metres();
let ratio = (a / b)?;
let parameter = Real::one() - &ratio * &ratio;
let quadrant = Length::metres(b * Real::elliptic_e_complete(&parameter)?);
let half_pi = (Real::pi() / Real::from(2))?;
let endpoint = half_pi.elliptic_e(&parameter)?;
assert!(quadrant.as_metres().certified_rational_interval(-64).is_some());
assert!(endpoint.certified_rational_interval(-128).is_some());
# Ok::<(), hyperspatial::Error>(())
```

This produces a scalar length for the defined ellipsoid. Coordinate-operation
receipts and physical measurement accuracy require their separate contracts.

Native inverse integrals supply the scalar basis for rectifying latitude:

```rust
use hyperspatial::Real;

let parameter: Real = "0.5".parse()?;
let integral_value: Real = "0.75".parse()?;
let amplitude = integral_value.clone().jacobi_amplitude(&parameter)?;
let rectifying = integral_value.clone().inverse_elliptic_e(&parameter)?;
assert!(amplitude.certified_rational_interval(-128).is_some());
assert!(rectifying.certified_rational_interval(-128).is_some());
assert_eq!(amplitude.elliptic_f(&parameter)?, integral_value);
assert_eq!(rectifying.elliptic_e(&parameter)?, integral_value);
let (sn, cn, dn) = integral_value.jacobi_sncndn(&parameter)?;
assert!((&sn * &sn + &cn * &cn).exact_rational_normal_form().unwrap().is_one());
assert!(dn.certified_rational_interval(-128).is_some());
let _positive_reciprocal = dn.inverse_ref()?;
# Ok::<(), hyperspatial::Error>(())
```

These inverse scalars retain every real period and support negative parameters.
Their arguments are dimensionless integral values; coordinate operations own
ellipsoid length scaling.
Jacobi `sn`, `cn` and positive `dn` share the retained amplitude and expose
exact unit and elliptic norm relations. Mathematical equality uses certificates;
`Real` structural equality does not promise one canonical expression for a value.
They do not yet supply the ellipsoidal transverse coordinate operation.

Complex continuation is available from the workspace's `hyperlattice` crate.
The examples using `Complex` also need the Hyperlattice path dependency.

```sh
cargo add hyperlattice --path /path/to/csgrs/crates/hyperlattice
```

```rust
use hyperlattice::Complex;
use hyperspatial::Real;

let parameter: Real = "-3".parse()?;
let argument = Complex::new("0.25".parse()?, "0.125".parse()?);
let (sn, cn, dn) = argument.jacobi_sncndn(&parameter)?;
let norm = &sn * &sn + &cn * &cn;
assert!(norm.re.exact_rational_normal_form().unwrap().is_one());
assert!(norm.im.exact_rational_normal_form().unwrap().is_zero());
assert!(dn.re.certified_rational_interval(-128).is_some());
assert!(dn.im.certified_rational_interval(-128).is_some());
# Ok::<(), hyperspatial::Error>(())
```

The parameter remains real and less than one. Complex `dn` can vanish or be
negative; known poles return `DivideByZero` and unresolved denominators return
`UnknownZero`. All six components remain native exact expressions. These
workspace additions are not a published-crate availability claim.

Jacobi's epsilon supplies a further rectification prerequisite. It is the
primitive of `dn²` with value zero at the origin and preserves additive
quasi-periods. Its argument is the Jacobi argument used by `sn/cn/dn`:

```rust
use hyperlattice::Complex;
use hyperspatial::Real;

let parameter: Real = "0.5".parse()?;
let u: Real = "0.25".parse()?;
let real_epsilon = u.clone().jacobi_epsilon(&parameter)?;
let recovered = real_epsilon.inverse_elliptic_e(&parameter)?.elliptic_f(&parameter)?;
assert!((recovered - &u).exact_rational_normal_form().unwrap().is_zero());
let epsilon = Complex::new(u, "0.125".parse()?).jacobi_epsilon(&parameter)?;
assert!(epsilon.re.certified_rational_interval(-128).is_some());
assert!(epsilon.im.certified_rational_interval(-128).is_some());
# Ok::<(), hyperspatial::Error>(())
```

The [epsilon contract](https://github.com/timschmidt/csgrs/blob/main/crates/hyperlattice/docs/admission-jacobi-epsilon.md) and
[spatial consumer admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e2-jacobi-epsilon.md) describe
its parameter domain, independent oracle and downstream composition.

The principal complex `atanh` excludes the real cuts at and beyond ±1.
The spatial layer can consume its real component as part of an axis length.

```rust
use hyperlattice::Complex;
use hyperspatial::*;
let value = Complex::new("0.5".parse()?, "0.5".parse()?).atanh()?;
// Compare mathematical values with certified bounds; Real equality is structural.
let expected = (Real::from(5).ln()? / Real::from(4))?;
let [lo, hi] = (value.re.clone() - expected).certified_rational_interval(-160).unwrap();
let bound = "1e-35".parse::<Real>()?.exact_rational().unwrap();
assert!(lo >= -bound.clone() && hi <= bound);
assert_eq!(value.im, (Real::from(2).atan()? / Real::from(2))?);
let mut context = Context::new(PredicatePolicy::STRICT, Limits::default());
let axis = &value.re * &value.re + Real::from(2);
let ellipsoid = Ellipsoid::from_axes(
    Length::metres(axis), Length::metres(Real::one()), &mut context,
)?;
assert_eq!(ellipsoid.receipt().certainty(), Certainty::Exact);
# Ok::<(), hyperspatial::Error>(())
```

Bounded parameter encodings also preserve exact native values through their
algebraic inverses. The scalar normalizer can replay the principal-root domain
proofs without a floating-point round trip. For example:

```rust
use hyperspatial::*;
let v = (Real::pi() / (Real::one() + Real::pi()))?;
let a = (&v / (Real::one() - &v * &v).sqrt()?)?;
let decoded = (&a / (Real::one() + &a * &a).sqrt()?)?;
assert_eq!((decoded - v).exact_rational_normal_form(), Real::zero().exact_rational());
# Ok::<(), hyperspatial::Error>(())
```

This scalar prerequisite does not yet implement Thompson/Lee inversion or
ellipsoidal Transverse Mercator. Unknown domain signs or exhausted proof budgets
remain unresolved; exact identities are never accepted by numerical closeness.

## Build and test

From the workspace root, run the crate checks or the broader development
drivers. The representation and coverage suites exercise the scalar owners
as well as their spatial consumers.

```sh
cargo test --locked -p hyperspatial --doc --all-features
RUSTDOCFLAGS="-D warnings" cargo doc --locked -p hyperspatial --no-deps --all-features --document-private-items
bash crates/hyperspatial/scripts/checks.sh
bash crates/hyperspatial/scripts/representation-checks.sh
python3 crates/hyperspatial/scripts/coverage.py
bash scripts/bench-reports.sh hyperspatial
```

CI runs the checks on stable Rust and the declared 1.95 MSRV, and compiles the
native library for `wasm32-unknown-unknown`. Coverage requires the rustup
`llvm-tools-preview` component and measures production lines/regions/functions
from library and integration tests. It enforces a 95% line floor. Branch
coverage and the 100% target remain open. The WASM build does not establish a
JavaScript binding or runtime consumer. Fuzz instructions are in
[fuzz/README.md](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/fuzz/README.md).
The optional `dispatch-trace` feature records scalar and predicate dispatch.
Development probes enable scalar serialization and use JSON separately.

## Development and admission records

- [Development plan](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/DEVELOPMENT.md): scope, ownership, proposed API, stages,
  and acceptance criteria.
- [Transverse chart admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e2-transverse.md): spherical
  equations, UTM selection, inverse relations and validation evidence.
- [Rust ecosystem comparison](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/ecosystem.md): available crates and their
  relationship to the existing workspace.
- [Earth and sky research](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/astronomy.md): celestial frames, time scales,
  observers, ephemerides, and reference workflows.
- [Scaffold admission record](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/2026-10-18-scaffold.md): the initial
  change contract and executed validation.
- [Native E1 admission record](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e1-native.md): current forward/local
  contracts, validation evidence and remaining work.
- [Testing integration](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/testing.md): compiler/target gates,
  production coverage, source-consumer and fuzz checks.
- [Closest-point inverse admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e1-inverse.md): inverse
  selection, exact equations, independent fixtures and qualified oracle results.
- [Representation and directed-testing admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e1-directed-testing.md):
  22 scalar recipes, 484 ordered pairs, cache configurations, dispatch traces
  and sanitized campaigns.
- [Spherical Mercator admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e2-mercator.md): projection
  domains, source identities, independent fixtures and development evidence.
- [Inverse-isometric scalar admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperreal/docs/admission-inverse-isometric-latitude.md):
  native oblate/prolate inversion, independent MPFR checks and Earth/local composition.
- [Legendre scalar admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperreal/docs/admission-legendre-integrals.md):
  native complete/incomplete elliptic integrals, unwrapped amplitudes, independent
  MPFR oracles and downstream representation gates.
- [Inverse Legendre admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperreal/docs/admission-inverse-legendre.md):
  Jacobi amplitude, inverse E, retained relations and certified root enclosures.
- [Jacobi admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperreal/docs/admission-jacobi.md): shared sn/cn/dn,
  positive branch, certified period reduction and exact norm relations.
- [Complex Jacobi admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperlattice/docs/admission-complex-jacobi.md):
  continuation, finite quarter-period points, poles and independent ODE checks.
- [Rational relation admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperreal/docs/admission-jacobi-rational-relations.md):
  bounded exact proofs and consumption of their retained certificates.
- [Complex spatial testing](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e2-complex-jacobi.md): all 484 ordered
  scalar pairs at each parameter sign, regime/cache cases, separate coverage
  floors and retained directed/sanitizer regressions.
- [Ellipsoidal Mercator admission](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/docs/admission/e2-ellipsoidal.md): exact inverse
  relations, open latitude evidence, shared projection rules and validation.

All changes follow the workspace [properties](https://github.com/timschmidt/csgrs/blob/main/properties.md) and
[admission protocol](https://github.com/timschmidt/csgrs/blob/main/docs/admission.md). The package is distributed under the
MIT license. See [LICENSE](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/LICENSE).
The inverse adapts GeographicLib’s MIT-licensed equations and retains the
[upstream notice](https://github.com/timschmidt/csgrs/blob/main/crates/hyperspatial/LICENSE-GEOGRAPHICLIB). `map_3d` and `proj4rs` are pinned
development dependencies for comparisons.
