<h1>
  Hyperphysics
  <img src="https://raw.githubusercontent.com/timschmidt/csgrs/main/crates/hyperphysics/doc/hyperphysics.png" alt="Hyperphysics logo" width="144" align="right">
</h1>

Hyperphysics describes physical inputs and checks mass properties, contact,
and discrete updates using exact real arithmetic.

Hyperphysics keeps authored physical facts visible before approximate
simulation or field engines consume them. It owns material provenance, bodies,
fixtures, physical shape interpretation, exact mass properties, contact and
support-map reports, force/step replay, and report-bearing thermal, optical,
electromagnetic, photochemical, diffusion, and fluid interfaces.

Real-time rigid-body simulation and general PDE solving belong to downstream
engines. Their proposals need separate validation.

This README describes crate version `0.3.0`.

## Primary types

| Type | Role |
| --- | --- |
| `ExactMaterial`, `MaterialId` | Material identity, density, and validation |
| `MaterialPropertyGraph`, `MaterialAssertion`, `SourceSpec` | Source-attributed physical properties |
| `ExactBody3`, `ExactFixture3`, `PhysicsShape3` | Body/fixture hierarchy and physical geometry |
| `ClosedTriangleMesh3`, `AxisAlignedBox3`, `Plane3`, `Ray3`, `Segment3`, `Triangle3` | Supported exact shape carriers |
| `MassPropertyReport3`, `SymmetricInertia3` | Exact uniform-density mass and inertia |
| `GjkQueryReport3`, `AabbContactReport3` | Convex and box contact/separation evidence |
| `ForceAccumulator3`, `StepReplayReport3`, `SystemDiagnostics3` | Exact force and integration replay |
| `FluidFixture3`, `FluidParticleTotals3` | Particle records and totals at one instant |
| `HypersolveResidualReplayReport` | Exact replay of coupled residual rows |

## Install

Use Rust 1.95 or newer. To use this unreleased version as a dependency,
point Cargo at the crate in your [CSGRS checkout](https://github.com/timschmidt/csgrs/blob/main/readme.md).

```sh
cargo add hyperphysics --path /path/to/csgrs/crates/hyperphysics
```

## Quick start

This checked example creates an exact material, fixture, and dynamic body.

<!-- quickstart:start -->
```rust
//! Construct a dynamic body with a unit box and a positive-density material.

use hyperphysics::{
    AxisAlignedBox3, BodyId, BodyKind, ExactBody3, ExactFixture3, ExactMaterial, FixtureId,
    MaterialId, PhysicsShape3, Real, Vector3,
};

/// Propagate construction errors and check that the body retained its single fixture.
fn main() -> hyperphysics::PhysicsResult<()> {
    let material = ExactMaterial::new(MaterialId::new("aluminum")?, "aluminum", Real::from(2700))?;
    let bounds = AxisAlignedBox3::new(
        Vector3::new([Real::from(0), Real::from(0), Real::from(0)]),
        Vector3::new([Real::from(1), Real::from(1), Real::from(1)]),
    )?;
    let fixture = ExactFixture3::new(
        FixtureId::new("fixture-0")?,
        PhysicsShape3::axis_aligned_box(bounds),
        material,
    );
    let body = ExactBody3::new(BodyId::new("body-0")?, BodyKind::Dynamic, vec![fixture]);

    assert_eq!(body.fixtures().len(), 1);
    Ok(())
}
```
<!-- quickstart:end -->

Run the example from the workspace root.

```sh
cargo run --locked -p hyperphysics --example basic
```

## Ownership and evidence

```text
geometry carrier + ExactMaterial
              │
         ExactFixture3
              │
          ExactBody3
              │
      setup/query/replay reports
              │
 approximate runtime or field adapter
```

Geometry crates own geometric truth. Hyperphysics assigns physical meaning and
validates the evidence required for mass, collision, material, and coupling
operations. Primitive floats belong at engine, rendering, diagnostic, or file
boundaries.

## API guide

### Materials and properties

- `MaterialId::new` and `ExactMaterial::new` create validated material identity,
  name, and exact density.
- `SourceSpec::new` identifies an authority and locator.
- `PropertyValue::{exact_scalar, interval, external_proposal}` distinguishes
  exact facts, exact intervals, and externally proposed replacements.
- `MaterialPropertyGraph::resolve` retains source evidence and intersects
  numeric claims only when their trimmed units, states and conditions agree.
  Two closed intervals that touch give a singleton interval. A proved conflict,
  incompatible scope and an undecided comparison have distinct statuses.
  With no numeric claim, the first external proposal can supply a fallback.
- `derive_isotropic_shear_modulus` uses `E / (2(1 + nu))` for exact values at
  the same state and condition, with a dimensionless Poisson ratio and a
  provably positive denominator. The report carries the modulus unit, sources
  and isotropic assumption. Full constitutive stability needs separate checks.
- `PhysicalPort` and `PhysicsCertificationReport` define explicit material and
  multiphysics handoff boundaries.

### Bodies, shapes, and mass

- `BodyId::new`, `FixtureId::new`, `ExactFixture3::new`, and
  `ExactBody3::new` build the body hierarchy.
- `Triangle3::new`, `ClosedTriangleMesh3::new`,
  `AxisAlignedBox3::new`, `Plane3::new`, `Ray3::new`, and `Segment3::new`
  construct supported exact shapes.
- `PhysicsShape3::{closed_triangle_mesh, axis_aligned_box,
  classification_report}` is the common physical shape carrier.
- `ClosedTriangleMesh3::to_hypermesh_exact` performs the explicit exact mesh
  conversion.
- `ClosedTriangleMesh3::{uniform_density_mass_properties,
  material_mass_properties}` and, for native Hypermesh geometry,
  `triangle_mesh_uniform_density_mass_properties` compute exact
  oriented-triangle volume, center of mass, and symmetric inertia as a
  `MassPropertyReport3` with a `MassPropertyCertificate3`.
  `ClosedTriangleMesh3::new` only requires a nonempty triangle list. The
  caller must ensure closure and consistent winding. Even a certified nonzero
  signed volume cannot establish those mesh properties.

### Classification and collision

- Shape `classify_point` methods report exact box, plane, or triangle point
  relations.
- `Plane3::{classify_ray, classify_segment}` reports supported ray/segment
  relations without tolerance inflation.
- `AxisAlignedBox3::{certified_disjoint, support_map}` exposes broad-phase and
  support evidence.
- `AxisAlignedBox3` implements `ExactSupportMap3`. Other convex shapes must
  supply a member maximizing the requested dot product, or return an error.
  Any maximizer is valid on a tie. The query trusts that contract.
- `gjk_query_3d` uses the default limits. `gjk_query_3d_with_config` takes one
  initial support pair even with zero iterations, subject to the work budget.
  Each iteration projects the origin onto the current difference simplex.
  Origin membership includes touching. Support optimality or repeated support
  can certify separation. Completed reports carry paired closest points,
  squared distance and distance.
- `GjkTermination3::IterationLimit` leaves a pending simplex.
  `GjkTermination3::SolverUnknown` and `GjkTermination3::PredicateUnknown`
  retain the available local evidence. All three give
  `GjkClassification3::Unknown` and withhold global witnesses and distances.
  A denied projection returns `PhysicsError::SimplexProjection`. A refusal
  observed at a query checkpoint returns `PhysicsError::GjkWorkDenied`.
  Both expose the work receipt through the error chain. A failed final
  square root retains its scalar cause in `PhysicsError::ScalarOperation`.
- `AabbContactReport3::classify` distinguishes separation, touching and
  overlap. Separated boxes store three zeros. For boxes that meet, opposing-face
  travel can exceed the intersection width under containment. A degenerate
  box can touch with positive travel. Use `classification` to determine the
  relation.
- `ContactMaterial::new` validates restitution and friction properties.

### Forces, integration, and residual replay

- `ForceAccumulator3::{push, contributions, total_force}` retains individual
  authored force sources and their exact sum.
- `StepReplayReport3::symplectic_euler_replay` requires provably positive
  mass and duration. It uses `v_next = v + F * (dt / mass)`, then
  `x_next = x + v_next * dt`. The report keeps the total force. Keep the
  accumulator to recover the sources.
- `SystemDiagnostics3::from_mass_velocity` reports exact momentum and kinetic
  energy where supported.
- `HypersolveResidualReplayReport::replay` retains Hypersolve's
  `ResidualEvaluation` rows. A cancelled or unavailable numerical estimate
  leaves the exact value and structural sign available.
  `all_residuals_zero` checks the current normalized residual values. A strict
  inequality at equality has zero residual. Use `hypersolve::certify_candidate`
  to check satisfaction of the original relations.

Each replay checks one discrete update or one set of residuals.

### Thermal, optical, electromagnetic, process, and fluid carriers

- `ThermalMaterial::new`, `TemperatureField3`,
  `SteadySlabConductionReport::{through_slab, joule_heating}`,
  `HeatSource3`,
  `TransientThermalStepReport::energy_balance_step`, and
  `LumpedRcThermalStepReport::explicit_euler_step` provide exact-aware thermal
  setup and replay reports.
- `OpticalMedium`, `OpticalRay3`, and `OpticalInterface3` classify interfaces;
  `SnellNormalReport`, `FresnelNormalReport`, and
  `BeerLambertSlabReport::through_slab` expose supported optical calculations.
- `ElectromagneticMaterial::new`,
  `linear_isotropic_electric_response`, field regions, and boundary conditions
  retain electromagnetic setup and report status.
- `VatPhotopolymerWorkingCurve::replay`,
  `ReactionDiffusionTransport::diffusive_courant_report`, and related
  concentration/state carriers expose process-model decisions.
- `FluidFixture3::particle_totals` returns `FluidParticleTotals3` for the
  current particle records. It sums mass and momentum in stored order,
  including repeated handles. Empty totals are zero. Material and boundary
  labels do not enter the sums. Validate any edits to public fields separately.
  To check conservation, compare snapshots and account for exchanges and
  external forces.

These modules cover setup and individual calculations. General field and
particle evolution requires a solver.

### Certified point-mass motion

The optional `certified-flow` feature adds `dynamics::PointMassDynamics3` for
`x' = v, v' = F(t,x,v)/m`, with a fixed strictly positive exact mass. A
`dynamics::ForceFieldDefinition3` supplies three exact force expressions, time and
position/velocity symbol mappings, and source provenance. The force grammar is
Hypersolve's existing grammar. Supplied units and frame consistency remain authored
assumptions. `ForceAccumulator3::dynamics` snapshots constant contributions through
the existing force accumulator and retains every source/vector.

`certify_step` accepts a Hyperdynamics `PicardProposal<6>`. State lanes are
`[x,y,z,vx,vy,vz]`, allowing uncertain initial boxes. The returned physical report
retains the model and native source/proposal/policy/evidence. Only successful native
statuses expose a certified tube and endpoint. `integrate` retains the full attempt
history and distinguishes a certified prefix from whole-horizon completion. Only
certified spans establish continuous trajectory bounds. Derived endpoint
boxes can feed later operations.

Hypersolve owns expression validation and differentiation, Hyperinterval/Hyperlattice
own enclosure arithmetic, and Hyperdynamics owns existence/uniqueness and evolution
verification. The physical adapter introduces no second integrator. Original force
guards, exact mass and its full strict positivity receipt remain available. Invalid
or unresolved mass, invalid source/bindings, failed enclosures and exhausted/cancelled
attempts retain typed outcomes. Empty state sets do not bypass model/time validation.

Pass one `hyperdynamics::field::EnclosureBudget` through construction and
subsequent calls. Its bounded graph view shares the configured counter.
Scalar positivity/refinement, payload/source strings, total heap bytes and cancellation
within scalar operations or constant-force accumulation remain outside a whole-resource
claim. Replay the mass, full original force graph, symbol mappings, provenance and
requests through constructors. Serialized flags alone cannot certify success.
Variable/uncertain mass, rotations, contacts/impulses and coupled bodies need separate
contracts. This feature does not certify physical correctness of an authored force law.

## Guarantees and boundaries

- Physical setup values use `hyperreal::Real` and exact Hyperlattice vectors.
- Mesh mass properties use exact oriented triangle decompositions.
- Material reports preserve source, exact value or interval, conflicts, and
  replacement status.
- Contact reports prefer exact classification or explicit uncertainty over
  hidden margins.
- External engine state is a proposal until the required exact residual or
  diagnostic replay succeeds.
- Retained bodies, fixtures, AABBs, support maps, property graphs, and residual
  rows keep exact work compact instead of expanding every carrier into a
  sampled field.

Current collision support includes generic GJK over `ExactSupportMap3` and a
built-in AABB implementation. Penetration depth, contact manifolds, impulse
solving, continuous collision, and complete field evolution are outside the
current certified API.

## Feature flags

| Feature | Default | Purpose |
| --- | --- | --- |
| `certified-flow` | no | Continuous point-mass enclosures through Hyperdynamics with field support |
| `dispatch-trace` | no | Exact-dispatch instrumentation across scalar and geometry dependencies |

## Validation and performance

From the workspace root, run the default and opt-in suites separately.

```sh
cargo fmt --all -- --check
cargo test --locked -p hyperphysics
cargo test --locked -p hyperphysics --all-features
cargo clippy --locked -p hyperphysics --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --locked -p hyperphysics --no-deps --document-private-items --all-features
```

Measured benchmarks, dispatch-trace expectations, and the reference-guided
performance audit are recorded in [PERFORMANCE.md](PERFORMANCE.md). Fuzz
ownership and replay instructions live in [fuzz/README.md](https://github.com/timschmidt/csgrs/blob/main/crates/hyperphysics/fuzz/README.md).

## References

These sources cover the mechanics, collision, mass-property, and multiphysics
models represented by the crate:

- Gilbert, E. G., Johnson, D. W., and Keerthi, S. S. “A Fast Procedure for
  Computing the Distance Between Complex Objects in Three-Dimensional Space.”
  *IEEE Journal on Robotics and Automation* 4(2), 1988.
  [DOI: 10.1109/56.2083](https://doi.org/10.1109/56.2083).
- Mirtich, B. “Fast and Accurate Computation of Polyhedral Mass Properties.”
  *Journal of Graphics Tools* 1(2), 1996.
  [DOI: 10.1080/10867651.1996.10487458](https://doi.org/10.1080/10867651.1996.10487458).
- Marsden, J. E., and West, M. “Discrete Mechanics and Variational
  Integrators.” *Acta Numerica* 10, 2001.
  [DOI: 10.1017/S096249290100006X](https://doi.org/10.1017/S096249290100006X).
- Stewart, D. E., and Trinkle, J. C. “An Implicit Time-Stepping Scheme for
  Rigid Body Dynamics with Inelastic Collisions and Coulomb Friction.”
  *International Journal for Numerical Methods in Engineering* 39(15), 1996.
  [DOI](https://doi.org/10.1002/(SICI)1097-0207(19960815)39:15%3C2673::AID-NME972%3E3.0.CO;2-I).
- Landau, L. D., and Lifshitz, E. M. *Theory of Elasticity*, 3rd ed.
  Butterworth-Heinemann, 1986.
- Carslaw, H. S., and Jaeger, J. C. *Conduction of Heat in Solids*, 2nd ed.
  Oxford University Press, 1959.
- Maxwell, J. C. “A Dynamical Theory of the Electromagnetic Field.”
  *Philosophical Transactions of the Royal Society of London*, 1865.
  [DOI: 10.1098/rstl.1865.0008](https://doi.org/10.1098/rstl.1865.0008).
- Beer, A. “Bestimmung der Absorption des rothen Lichts in farbigen
  Flüssigkeiten.” *Annalen der Physik und Chemie*, 1852.
  [DOI: 10.1002/andp.18521620505](https://doi.org/10.1002/andp.18521620505).
- Fick, A. “Ueber Diffusion.” *Annalen der Physik* 170(1), 1855.
  [DOI: 10.1002/andp.18551700105](https://doi.org/10.1002/andp.18551700105).
- Monaghan, J. J. “Smoothed Particle Hydrodynamics.”
  *Annual Review of Astronomy and Astrophysics* 30, 1992.
  [DOI: 10.1146/annurev.aa.30.090192.002551](https://doi.org/10.1146/annurev.aa.30.090192.002551).
- Ihmsen, M., Cornelis, J., Solenthaler, B., Horvath, C., and Teschner, M.
  “Implicit Incompressible SPH.” *IEEE TVCG* 20(3), 2014.
  [DOI: 10.1109/TVCG.2013.105](https://doi.org/10.1109/TVCG.2013.105).
- Bender, J., and Koschier, D. “Divergence-Free Smoothed Particle
  Hydrodynamics.” *Proceedings of SCA*, 2015.
  [DOI: 10.1145/2786784.2786796](https://doi.org/10.1145/2786784.2786796).
- Yap, C. K. “Towards Exact Geometric Computation.” *Computational Geometry*
  7(1–2), 1997.
  [DOI: 10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).

## Acknowledgements

Hyperphysics builds on
[Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal),
[Hyperlattice](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlattice),
[Hyperlimit](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlimit),
[Hypermesh](https://github.com/timschmidt/csgrs/tree/main/crates/hypermesh), and
[Hypersolve](https://github.com/timschmidt/csgrs/tree/main/crates/hypersolve). The cited scientific
work informs the report models without implying source-code derivation.

## License and contributing

Licensed under the [MIT License](LICENSE) or the
[Apache License 2.0](LICENSE-APACHE), at your option.

Bug reports should include exact shape/material inputs, the operation, enabled
features, and the complete report. Before proposing a change, run formatting,
the focused regression, all-feature tests, and strict Clippy.

## Extension protocol

Extensions follow the stack-wide [admission protocol](https://github.com/timschmidt/csgrs/blob/main/docs/admission.md).
It defines the exactness, certainty, boundary, cache, validation, and evidence
requirements shared by the Hyper crates.
