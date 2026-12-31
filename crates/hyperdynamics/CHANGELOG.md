# Changelog

## 0.1.0 (unreleased)

- Reachability reports partition and history storage failures. A stopped
  search retains earlier proofs and publishes no whole-request cover.
  The entry limit includes all prefixes and their native search records.

- The performance atlas reports the maximum nonconstant sensitivity
  terms actually retained per step. A zero-duration run has depth zero.

- Taylor programs, step contributions, adaptive histories and sensitivity
  tables report storage refusal. Endpoint and path terms stay paired.
  An adaptive step advances only after its accepted index is stored.

- QR and affine-noise replay now require explicit method choices, including
  nullable fields. See the [caller changes](../../docs/MIGRATIONS.md#record-qr-and-affine-noise-choices-2026-12-30).
- QR transport, window projections and Taylor and affine evolution histories
  report storage refusal. Stopped horizons retain the accepted prefix.

- RK4 proposals can now pad a finite trajectory whose full span overflows
  binary64. The proposer scales the endpoints separately in this case.
  Nonfinite padded bounds still fail before exact verification.

- With `serde`, `FlowTaylorCoefficients` supports serialization and
  deserialization so a replay can restore the selected coefficient method.

- Relative affine-column cutoffs now accept the full `u32` range, including
  thresholds below the minimum stored dyadic exponent. Equality retains a column.

- `FlowNoiseRequest` and `FlowNoiseEvolutionOptions` have a `remainder` field
  (`hypersolve::expression_program::TaylorRemainder`). It chooses the remainder
  form of the order-one endpoint model built over the noise columns.
  - `FlowNoiseEvolutionOptions::default()` uses `Adaptive`. With active
    variables, it keeps the mean-value remainder when each output's remainder
    width is at most 1/16 of its polynomial range width. Otherwise it
    intersects the mean-value and Lagrange bounds for every output.
    Variable-free adaptive models use `Lagrange`.
  - The [27 November survey](../../INTERVAL_REFACTOR_PROGRESS.md#2026-11-27-adaptive-endpoint-remainders-become-the-noise-default)
    compared four nonlinear fields from narrow boxes. Adaptive runs were
    2.5–3.5× faster than Lagrange with 0.1–1.4% wider endpoints. A fifth
    run used a wider Van der Pol box, with identical endpoint widths at
    about 4% extra cost.
  - `MeanValue` reuses the regularity Jacobian to avoid bounding second-order
    coefficients over every column. In the separate
    [long-tier experiment](../../INTERVAL_REFACTOR_PROGRESS.md#2026-11-27-mean-value-remainder-for-the-long-tier-opt-in),
    switching from `Lagrange` to `MeanValue` reduced oscillator point time
    from 701 to 328 ms and box time from 711 to 331 ms. The oscillator
    widths were identical. Riccati times fell from 16.4 to 10.1 ms for
    the point and from 20.1 to 11.6 ms for the box, with endpoint widths
    increasing by 0.01% and 0.14% respectively.
  - Use `Lagrange` for the previous remainder choice. To recover settings
    from before 26 November, also select `FlowTaylorCoefficients::Formulas`.
    See the [migration notes](../../docs/MIGRATIONS.md#hyperdynamics-affine-noise-endpoint-remainders-2026-11-27).
  - Struct literals and serialized inputs of either type need the field.

- `FlowTaylorProgram::with_coefficients(FlowTaylorCoefficients::Recurrence)`
  encloses each step's trajectory Taylor coefficients with Hypersolve's
  Taylor-mode ODE recurrence instead of natural evaluation of the prepared
  Lie-derivative stage formulas, falling back to those formulas whenever a
  recurrence is unavailable on the step's boxes. `restrict_order` keeps the
  method. `Recurrence` is the default (owner decision, 26 November), so
  programs prepared by the adaptive controller and QR evolution use it as
  well. Select `Formulas` for the previous coefficient method. In the
  [short-tier comparison](../../INTERVAL_REFACTOR_PROGRESS.md#2026-11-26-opt-in-taylor-mode-ode-coefficients-for-trajectory-taylor-steps),
  nontrivial fields ran 11–37% faster. Recurrence widened 28 reported
  lane widths by at most 2.27 × 10⁻¹¹ relative. Constant and turnaround
  fields ran 3–6% slower. The separate transcendental quotient test gave a 5% narrower
  endpoint.
- `QrProposalPolicy::default()` is now `Backoff { maximum_interval: 16 }`
  (owner decision, 26 November). See `docs/MIGRATIONS.md`.

- `QrEvolutionOptions::proposals` selects a frame-proposal schedule.
  `QrProposalPolicy::Backoff { maximum_interval }` runs only the
  incoming chart for doubling runs of windows after it wins, and compares every
  window again after a proposed win.
  Windows gain `deferred()` and `choice()`; `comparison()`
  is `None` for a deferred window. Select `EveryWindow` explicitly
  to compare in every window.

- Add opt-in `flow-sensitivity`: `EvolutionReport::sensitivity` encloses the
  derivative of the flow with respect to the initial state over a certified
  native evolution, at each segment end, across each segment and at the
  horizon. It reuses the source's Picard Jacobians and contraction bounds,
  sums time-ordered Peano–Baker terms as independent interval products with a
  certified geometric tail, and composes segments on the left. Stopped
  sources with a certified prefix retain their status and expose only
  prefix derivatives. A stop before any certified segment is an error.
  A failed sensitivity calculation publishes no derivative evidence.
  `FlowTaylorEvolution`, `AdaptiveTaylorEvolution`, `CoordinateEvolution`,
  `QrEvolution` and `FlowNoiseEvolution` gain the same `sensitivity` method.
  Noise runs reuse the Picard proof each correlated segment consumed, which
  starts from the affine state's hull. On the Van der Pol probe through
  `t = 1/4` from a box of radius `2^-6`, the reported derivative widths
  were 12–36% narrower than the native evolution. Chart runs conjugate
  chart-coordinate derivatives by the exact chart and inverse, and QR runs
  compose the exact linear part of each certified frame transition.
  A stopped QR run contributes only completed windows.
  `FlowSensitivity<N, S>` names its source type, and `SensitivityError<F>`
  carries that source's own failure. Read status and reached time through
  `source()`.

- Correlated flow endpoints can fold columns whose certified variation is
  below `2^-column_cutoff_bits` times the largest into residuals, rebuilding
  the noise model with the significant prefix as its capacity.
  `FlowNoiseEvolutionOptions::default()` uses a 16-bit cutoff. Transported
  linear boxes previously kept negligible fresh residual columns up to
  `maximum_noise`, which cost time and exhausted budgets at large capacities.

- Correlated flow endpoints can round their exact center and columns down
  onto the policy grid (`round_coefficients`), adding each enclosed rounding
  error, scaled by its parameter domain, to its row's residual. The
  `FlowNoiseEvolutionOptions` constructor default enables rounding. Exact coefficients previously grew until nonlinear horizons
  such as Van der Pol, Lotka-Volterra and Lorenz stopped after two steps with
  `SizeExhausted`.

- The adaptive Taylor controller prepares each higher candidate order by
  continuing the previous order's retained stages, differentiating only the
  missing normalized Lie coefficients. Prepared programs equal fresh
  `flow_taylor` preparations stage by stage.

- Add opt-in `flow-noise-evolution`: `FlowTaylorProgram::integrate_noise`
  searches bounded native step durations while carrying the complete affine
  outer endpoint into each next search, reusing accepted Picard proofs and
  retaining every attempt, certified prefix and typed failure.

- Add opt-in correlated Taylor flow endpoints with retained affine columns,
  explicit fresh residual inputs, complete trajectory/parameter remainder proofs,
  bounded column selection, checked continuation and replay from original inputs.

- Share prepared trajectory coefficient graphs across lower polynomial orders,
  retaining the complete selected remainder stage and original source guards.

- Add an optional Taylor noise field-image consumer with exact cancellation
  assertions and subsequent use of its explicit Cartesian enclosure.


- Add opt-in automatic finite-window QR evolution with exact frame/transport proofs,
  explicit Picard or trajectory Taylor endpoints, retained attempts and typed failure.

- Add opt-in bounded adaptive trajectory Taylor order/step selection, with exact
  local remainder limits and retained native searches, rejected quality and proofs.

- `EnclosureBudget::graph_budget` exposes a bounded view for domain-adapter
  source validation/compilation and bookkeeping. It shares the existing work
  counter and limits without exposing mutable counter replacement.

- Add optional whole-horizon trajectory Taylor evolution with retained native search history and complete remainders.

- Add opt-in exact QR coordinate construction with orthogonality and reconstruction evidence.

- Add opt-in exact source-bound coordinate transitions for direct chart transport.

- Add optional trajectory Taylor enclosures over certified Picard tubes, with
  source-bound normalized Lie coefficients, complete next-order remainders,
  analytic time/state domain proofs, typed failure and fresh-process replay.

- Add fixed exact state charts and source-bound Picard tube/endpoint transport with explicit final materialization failures.
- Add a nonlinear-field affine Taylor observable example with explicit downstream projection.
- Add optional midpoint-centered field Taylor models, retaining exact source,
  time/state bindings, coefficient/remainder evidence and native images.
  Subdomain reuse preserves the original grid and global remainder. Empty/unit
  products, shared budgets and typed failures remain explicit.

- Add optional finite endpoint covers with explicit infinity-norm epsilon
  thickening, exact initial partitions and retained whole-cell/prefix evidence.
  Outward endpoint transport is checked before continuation and final publication.
  Bounded displacement-based proposals reuse the existing Picard authority;
  the original `integrate` proposal strategy and its reports remain unchanged.
  Stopped requests expose no full cover. Replay rebuilds source/request/policies.

- Add owned, replayable dyadic expression fields with explicit time/state
  dimensions, immutable structural identity and regenerated state Jacobians.
  Reuse native Cartesian carriers and source-domain checks, including empty and
  zero-dimensional products. Shared graph/arithmetic budgets preserve typed
  exhaustion and retry; scalar refinement and payload costs retain their
  documented accounting exclusions.
