# Changelog

## [0.3.0] - Unreleased

- Triangle reports can use a single nonzero normal coordinate. Unresolved
  triangle signs and point or segment plane sides now identify the operand
  and carry the strict refinement receipt in `UndecidedParameter`.

- Opt-in `certified-flow` builds source-bound Newtonian force fields for fixed
  exact mass, retaining strict mass evidence and original force provenance.
  `ForceAccumulator3::dynamics` supplies constant-force models; physical step and
  horizon reports retain Hyperdynamics certificates and typed rejected attempts.
  Existing discrete Euler replay is unchanged.

### Deprecated

- Use `FluidFixture3::particle_totals` and `FluidParticleTotals3` to sum one
  particle snapshot. The old `conservation_report` method and
  `FluidConservationReport3` alias remain available for one release.
- Use `StepReplayReport3::symplectic_euler_replay` for the velocity-first
  update. The deprecated `explicit_euler_replay` keeps its original policy
  label and arithmetic for one release.

### Breaking

- Handle `PhysicsError::GjkWorkDenied` when the enclosing work scope refuses
  a query at entry, around a later support pair or before publication.
  Projection refusals still use `SimplexProjection(WorkDenied(_))`. Both
  expose the budget receipt as their source. A failed distance square root
  now returns `ScalarOperation` with the scalar cause.

- Resolved values and derived shear moduli carry their material measurement scope.
  Exhaustive error matches must handle `UnresolvedElasticInputs` and
  `IncompatibleElasticScope`. A missing elastic input can still yield `Ok(None)`.

- Material resolution intersects comparable closed enclosures and checks exact
  assertions against each band. Handle `InvalidInterval`, `IncompatibleScope`
  and `Undecided { needed, stage }` in resolution reports. Interval construction
  returns `UndecidedParameter` when strict comparison needs refinement.

- Match `UnknownSignedVolume { min_precision }` for an unresolved volume sign
  and `ResidualEvaluation(error)` for an expression evaluation failure.
  The latter exposes the original Hypersolve error through the error chain.
- `all_residuals_zero` checks current normalized values after public-field edits.

- Plane queries reject a proved zero normal with `ZeroPlaneNormal`. Shape
  and optical ray queries reject a proved zero direction with `ZeroRayDirection`
  and retain the strict receipt for unresolved inputs in `UndecidedParameter`.
  A valid ray starting on the plane has an intersection at parameter zero.

- Exhaustive error matches must handle `UndecidedParameter`,
  `ScalarOperation`, `NegativeHeatGeneration` and `NegativeOpticalDepth`.
  Unresolved physical sign and fraction checks carry the predicate receipt.
- Thermal, optical and photochemical formulas recheck current operands after
  public-field edits. Electric constitutive responses inherit the supplied
  material's qualification.

- Mass certificates carry mesh construction evidence across cache hits.
  Raw triangle lists have untracked source history.
- Exhaustive matches on `PhysicsError` must handle `UndecidedDensity` and
  `MassPropertyDivision`. These preserve strict predicate and scalar failures.

- `PhysicsError` gains `TriangleIndexOutOfBounds` and `IntegrationPolicy`
  gains `SymplecticEulerReplay`. Both enums are exhaustive, so `match`
  expressions over them must handle the new variants.
- `MaterialPropertyGraph::resolve` compares exact assertions by certified value
  instead of structural equality. Numerically equal assertions written in
  different forms now resolve to one value. Unresolved agreement retains the strict predicate receipt in
  `PropertyResolutionStatus::Undecided`.

### Added

- Exact GJK collision and distance queries: `gjk_query_3d` and
  `gjk_query_3d_with_config` over any pair of `ExactSupportMap3` shapes. A
  `GjkQueryReport3` carries the intersection classification, termination
  reason, iteration count and simplex. Only completed queries supply closest
  points, squared distance and distance. `IterationLimit` retains the
  pending simplex and reports `Unknown`.
- `triangle_mesh_uniform_density_mass_properties` computes uniform-density mass
  properties of a `hypermesh::TriangleMesh`. Out-of-range triangle indices
  return `PhysicsError::TriangleIndexOutOfBounds`. Repeated queries on the
  same mesh buffers and density reuse the result from a per-thread cache of
  eight entries.
- `ClosedTriangleMesh3::to_hypermesh_exact` converts a physics mesh to a
  `hypermesh::TriangleMesh` and returns Hypermesh's error if polygon-soup
  preparation fails.
- `StepReplayReport3::symplectic_euler_replay` names the velocity-first
  (symplectic) Euler update that `explicit_euler_replay` has always performed.
  `explicit_euler_replay` keeps its policy label and results.
- `BeerLambertSlabReport::transmittance` evaluates `exp(-optical_depth)` as an
  exact real on demand after checking the current depth is nonnegative.
- `dispatch-trace` feature, which forwards the exact-dispatch instrumentation
  of `hyperreal`, `hyperlattice`, `hyperlimit`, and `hypermesh`.

### Changed

- The crate package includes `PERFORMANCE.md` and the runnable `basic`
  example. The quick start uses only Hyperphysics exports.

- Sign and ordering decisions use `hyperlimit`'s strict predicate policy
  (`PredicatePolicy::STRICT`) instead of `Real::refine_sign_until(-64)` or
  `PartialOrd`. Box, plane, segment, and AABB contact classification delegate
  to the matching `hyperlimit` predicates. Decisions the policy cannot certify
  still return the existing unknown or error outcome.
- New dependencies on `hyperlimit` and `hypermesh`.
- Mass properties accumulate exact numerators and divide once per mesh rather
  than once per triangle. Triangle point classification derives its result from
  the edge signs it already computed. `PERFORMANCE.md` records local
  benchmark medians before and after these changes, for example 3.669 µs to
  1.287 µs for the exact triangle point report.
- License is now `MIT OR Apache-2.0` (was `Apache-2.0`).
- Declares a minimum supported Rust version (MSRV) of 1.95.0; 0.2.1 declared
  none.
- Development moved to the
  [csgrs repository](https://github.com/timschmidt/csgrs), which the
  `repository` field now names.

### Removed

- The empty placeholder `hyperphysics` binary target.

For 0.2.1 and earlier, see [crates.io](https://crates.io/crates/hyperphysics/versions).
