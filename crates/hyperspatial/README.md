# hyperspatial

`hyperspatial` is the native geospatial and astronomical coordinate
transformation layer of the Hyper geometry workspace. Its first development
target is Earth geodesy, map projections, and local reference frames. Later
work connects terrestrial positions to celestial frames, observers, and
ephemerides.

The first implementation provides exact angular/length units, validated
spherical/oblate/prolate ellipsoids, geodetic/ECEF conversion, and anchored
ENU/NED position/vector transforms, plus spherical/pseudo-Mercator and
ellipsoidal Mercator projections, the spherical transverse chart, and UTM
zone/hemisphere selection.
Reference identity, coordinate epoch,
source construction and predicate evidence survive supported compositions.
`Receipt::ancestry()` visits each reachable evidence node once, including
qualified inputs on intermediate nodes. `Receipt::parents()` exposes the
ordered links from one operation to its immediate inputs.
The package is unpublished; the development plan is still in progress.

Native implementations will reuse `hyperreal`, `hyperlattice`, and `hyperlimit`.
All production numerical quantities, including coordinate epochs, use
`hyperreal::Real` or types backed by it. External crates are development-only
test/benchmark oracles and algorithmic inspiration.
Results must preserve exact input meaning and distinguish numerical certainty
from model approximation, measurement uncertainty, and dataset provenance.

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

Latitude validation has explicit policy and typed failure. Longitude wrapping
is opt-in; an unrolled pole longitude determines the local meridian. Local
coordinates belong to a particular prepared anchor; cloning a frame preserves
that identity. Moving to a different anchor requires conversion through ECEF.
Vector transforms rotate without the position origin translation.
The inverse selects the closest point on the ellipsoid, including ordinary
negative heights. It reports ambiguity at the centre, on the oblate equatorial
medial disk and on the prolate axial medial segment. Their unique cusp endpoints
remain supported. At a pole, `PoleMeridian::Use(longitude)` explicitly chooses
the meridian for subsequent local frames; `Reject` returns a typed ambiguity.
Forward and inverse batch APIs return complete output or an error.
`SphericalMercator` uses the source ellipsoid's equatorial radius and preserves
ellipsoidal height. Its parameters include scale, central meridian and false
origin. Longitude policy explicitly preserves turns, rejects outside the
principal strip, or wraps relative to the central meridian. Poles return a
typed singularity; Web tile clipping is not implicit. Prepared projections
retain their identity, model, source coordinates and certainty through inversion.
`EllipsoidalMercator` uses both axes and supports oblate, spherical and prolate
surfaces. Its inverse retains an exact refinable equation and an open-latitude
proof, including for very large finite northings. Cloning the `Latitude` retains
that relation; extracting its scalar and reconstructing it requires new domain
validation. A relation is reused only for the same represented axis ratio.
`Angle` and `Length` equality follows `Real` structural equality. Use native
certified scalar comparisons when mathematical equality of different expressions
is required.

`SphericalTransverseMercator` prepares a genuine sphere. Its chart includes
both poles and longitude differences up to ±90°; the two equatorial edges
are singular. Inversion at a geographic pole requires `PoleMeridian::Use`.
Finite eastings may be arbitrarily large: the inverse uses scaled exponential
forms and retains a joint latitude/longitude relation for exact reprojection.
Changing the latitude or central meridian invalidates reuse of that relation.
Longitudes from the ECEF and Mercator inverses carry their source qualification
and numerical certainty in `Longitude::receipt`. Cloning the longitude into
a new position, projection definition or pole convention preserves that history.

`UtmSelection` classifies canonical angles in longitude [-180°,180°), latitude
[-80°,84°), including Norway/Svalbard exceptions. It retains the original
position and decisions. Its parameter set and the central meridian taken from
that set both carry the selection receipt. Selection does not perform ellipsoidal UTM projection.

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

`Limits` bounds work checkpoints, batch length and evidence depth. These are
not scalar heap-byte or wall-clock bounds. Cancellation is cooperative between
native calls and cannot change the meaning of an already returned coordinate.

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
Add that native crate as a direct dependency when using `Complex`:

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

The [epsilon contract](../hyperlattice/docs/admission-jacobi-epsilon.md) and
[spatial consumer admission](docs/admission/e2-jacobi-epsilon.md) describe
its parameter domain, independent oracle and downstream composition.

Ellipsoidal Transverse Mercator/UTM, geodesics, datum operations,
serialization, celestial/observer transformations
and ephemerides remain under development.
No physical accuracy is inferred from exact evaluation of a model. Raw Cartesian
ingress requires an explicit `InputProvenance`; missing uncertainty stays unknown.

- [Development plan](DEVELOPMENT.md): scope, ownership, proposed API, stages,
  and acceptance criteria.
- [Transverse chart admission](docs/admission/e2-transverse.md): spherical
  equations, UTM selection, inverse relations and validation evidence.
- [Rust ecosystem comparison](docs/ecosystem.md): available crates and their
  relationship to the existing workspace.
- [Earth and sky research](docs/astronomy.md): celestial frames, time scales,
  observers, ephemerides, and reference workflows.
- [Scaffold admission record](docs/admission/2026-10-18-scaffold.md): the initial
  change contract and executed validation.
- [Native E1 admission record](docs/admission/e1-native.md): current forward/local
  contracts, validation evidence and remaining work.
- [Testing integration](docs/admission/testing.md): compiler/target gates,
  production coverage, source-consumer and fuzz checks.
- [Closest-point inverse admission](docs/admission/e1-inverse.md): inverse
  selection, exact equations, independent fixtures and qualified oracle results.
- [Representation and directed-testing admission](docs/admission/e1-directed-testing.md):
  22 scalar recipes, 484 ordered pairs, cache configurations, dispatch traces
  and sanitized campaigns.
- [Spherical Mercator admission](docs/admission/e2-mercator.md): projection
  domains, source identities, independent fixtures and development evidence.
- [Inverse-isometric scalar admission](../hyperreal/docs/admission-inverse-isometric-latitude.md):
  native oblate/prolate inversion, independent MPFR checks and Earth/local composition.
- [Legendre scalar admission](../hyperreal/docs/admission-legendre-integrals.md):
  native complete/incomplete elliptic integrals, unwrapped amplitudes, independent
  MPFR oracles and downstream representation gates.
- [Inverse Legendre admission](../hyperreal/docs/admission-inverse-legendre.md):
  Jacobi amplitude, inverse E, retained relations and certified root enclosures.
- [Jacobi admission](../hyperreal/docs/admission-jacobi.md): shared sn/cn/dn,
  positive branch, certified period reduction and exact norm relations.
- [Complex Jacobi admission](../hyperlattice/docs/admission-complex-jacobi.md):
  continuation, finite quarter-period points, poles and independent ODE checks.
- [Rational relation admission](../hyperreal/docs/admission-jacobi-rational-relations.md):
  bounded exact proofs and consumption of their retained certificates.
- [Complex spatial testing](docs/admission/e2-complex-jacobi.md): all 484 ordered
  scalar pairs at each parameter sign, regime/cache cases, separate coverage
  floors and retained directed/sanitizer regressions.
- [Ellipsoidal Mercator admission](docs/admission/e2-ellipsoidal.md): exact inverse
  relations, open latitude evidence, shared projection rules and validation.

The next transverse-rectification prerequisite is native principal complex
`atanh`, with explicit cut and pole behavior. Its outputs can be consumed by
the same Real-backed geometry layer:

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

From the repository root:

```sh
bash crates/hyperspatial/scripts/checks.sh
bash crates/hyperspatial/scripts/representation-checks.sh
python3 crates/hyperspatial/scripts/coverage.py
bash scripts/bench-reports.sh hyperspatial
```

CI runs the checks on stable Rust and the declared 1.95 MSRV, and compiles the
native library for `wasm32-unknown-unknown`. Coverage requires the rustup
`llvm-tools-preview` component and measures production lines/regions/functions
from library and integration tests. It enforces a 95% line floor; branch
coverage and the 100% target remain open. The WASM build does not establish a
JavaScript binding or runtime consumer. Fuzz instructions are in
[fuzz/README.md](fuzz/README.md).
The optional `dispatch-trace` feature enables native Hyper-stack diagnostics;
it introduces no alternate numerical implementation. JSON and representation
serialization support used by the development probes are dev dependencies.

All changes follow the workspace [properties](../../properties.md) and
[admission protocol](../../docs/admission.md). The package uses the repository's
MIT license; see [LICENSE](./LICENSE).
The inverse algebra adapts GeographicLib's MIT-licensed equations; its
[upstream notice](LICENSE-GEOGRAPHICLIB) is retained. `map_3d` is a pinned
development-only oracle; it is absent from the normal dependency graph.
