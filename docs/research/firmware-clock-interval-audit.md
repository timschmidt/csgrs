# Firmware clock interval ownership and publication

This Phase 0/9 audit covers the clock interval path at firmware commit
`2d68e82b7341db7b747b20e4ad1455a4c1113a00`, source `crates/alumina-clock/src/lib.rs`,
SHA-256 `343434a6947fcf91aef655cba8e36a4788d03d43b7dee9bc063ae1512e94fa50`. It updates two old lexical clock inventory rows
and adds eleven omitted state/report/operation declarations. This record originally left 50 firmware candidates unreviewed. The later
[FOC audit](firmware-foc-interval-audit.md) and
[remaining-entry audit](firmware-remaining-interval-audit.md) classify those entries. This is not completion
of the firmware audit, migration, HIL qualification or interval plan.

The later [inverse clock regression](#inverse-clock-regression) affects
this same clock source. The earlier acceptance-counter repair and its
measurements cover a separate operation.

## Authority and ownership

`ClockEstimator` stores a boot-scoped affine outer envelope: `u128` scaled rate
bounds, `i128` scaled offset bounds, and exact integer timestamps/cycle counts.
It is a fixed-size `Copy` value with no allocation. `alumina-clock` is `no_std`
and enables Hyperinterval's integer feature; no arbitrary-precision backend is
needed. Model and prediction structs have no serde or native replay codec.
Canonical heartbeat inputs retain their checked wire representation. Rebuilding
the model from accepted observations establishes the envelope; a copied midpoint
or serialized status is not a substitute for that evidence.

| Declaration | Retained domain role / generic owner |
| --- | --- |
| `ClockEstimationPolicy` | Clock-specific drift, round-trip, freshness, sample-count and deadline constraints |
| `ClockEstimator` | Causal intersection, boot/sample identity, health/deadline evidence and publication |
| `ClockPrediction` | Future-start enclosure and admitted integer schedule; selected point retains its bounds |
| `ClockInstantEstimate` | Instant enclosure; midpoint is a display representative |
| `ClockUiEstimate` | Inverse-cycle enclosure with original cycle and boot/probe identity |
| `observe` | Validates heartbeat and sequence, constructs causal sample, delegates offset intersection to `IntegerRange`, publishes atomically |
| `predict` | Checks health/freshness and host/device lead/horizon; delegates integer midpoint/radius |
| `estimate_at` | Retains instant/freshness semantics without claiming future-start admission |
| `estimate_ui_for_cycle_interval` | Validates ordered cycle inputs and inverse uncertainty; delegates midpoint/radius |
| `cycle_bounds` | Uses `IntegerRange` scaling/addition and `integer_quotient_bounds`; retains units and checked narrowing |
| `earliest_ui_for_cycle` | Uses upper rate/offset but selects the ceiling before clipping at zero, losing fractional lower edges |
| `latest_ui_for_cycle` | Uses lower rate/offset but selects the floor before checked conversion, losing fractional upper edges |
| `scaled_offset` | Checked exact point arithmetic in clock units, not a generic interval implementation |

The declarations above and complete estimator implementation were reviewed.
Selected consumers were read at Interface `f5341f368`: client
`DeviceClockModel::accept_response`, prediction/inverse wrappers, and browser
clock qualification/lease-estimate consumption. The distributed simulator's
clock fixture and prediction consumer were reviewed. This does not claim an
exhaustive transitive call graph or a review of every firmware byte/storage
range matched by the original lexical scan.

## Reproduced failure and repair

At the accepted-sample counter limit, `observe` previously returned `Arithmetic`
after assigning the new sample's identity, timestamps and other model fields.
The regression reproduces this on `b9ecf8df5`: the failed observation changes
sample 2's metadata to sample 3 while the accepted counter stays at its maximum.
The client publishes its latest heartbeat only after `observe` succeeds, so
partial estimator publication violates the boundary between those owners.

The fix computes the prospective accepted count after existing validation and
intersection, before the first state assignment. It preserves the last legal
increment, earlier rejection ordering, existing typed error and diagnostic
rejection-counter semantics. It does not saturate the count or accept overflow.
The regression checks the whole estimator, published estimate, repeated failure,
earlier boot validation, and reset/reconstruction. It sets the private counter
to the boundary to avoid billions of otherwise ordinary exchanges; this is not
a full-duration endurance test.

## Reproduced qualification

Rust 1.88 passes all 602 native firmware tests/doctests (55 suites), strict
all-target Clippy and workspace formatting. The isolated Interface client passes
90 tests/doctests (3 suites) on Rust 1.95 and its WASM check. The clock crate builds
for WASM and Thumb with Rust 1.88, and Xtensa ESP32 with the installed ESP Rust
1.90 toolchain. Existing canonical heartbeat tests remain unchanged.

The existing clock-owner probe covers 24 frequency/offset/delay combinations,
including observation, prediction, instant and inverse queries. All 481 output/
wire/query/rejection records and zero-allocation measurements are identical to
the pre-fix baseline. Its release executable remains 423,712 bytes with 267,100
text bytes. The host `observe` symbol shrinks by 7 bytes. Eight CPU-0 ABBA blocks,
ASLR disabled, contain 960 timing samples / 5,898,240 completed probe operations.
Medians are 586.094 ns before and 584.945 ns after; this small difference supports
no observed median regression, not a claimed speedup or MCU-cycle result.

| Target | `observe` bytes before → after | Local frame before → after |
| --- | ---: | ---: |
| Thumb v7em hard-float | 1,862 → 1,814 | 408 → 408 bytes |
| Xtensa ESP32 | 3,193 → 3,159 | 464 → 464 bytes |

Target symbol sizes come from assembling compiler-emitted assembly, since the
Cargo LTO objects contain bitcode. Frame measurements cover this function's
own prologue only. They exclude callee/interrupt stack, final firmware linking,
flash fit, hardware cycles and HIL. Those broader release gates remain open;
no deployment or hardware safety claim follows from these local checks.

## Inverse clock regression

Firmware `9c874b2b8f9e10e7ab7fcbe6fe3d325add525fb7` still has the clock
source hash above. At Interface `ef5061183e4ccb741bb0e85fda253d1921232170`,
the client forwards the inverse interval and `src/distributed_schedule.rs`
uses the endpoints to bound target error and start-time spread. An inner
interval can understate both. The error belongs to the firmware's selection
from Hyperinterval's correct `(floor, ceiling)` pair.

Send at 1,000,000 ns and receive at 1,001,000 ns. With zero drift at 3 MHz,
device cycles 3,000 and 3,003 consume that entire microsecond. The offset
is zero. Cycles 3,004 through 3,005 give real edges 1,001,333⅓ and
1,001,666⅔ ns. The unmodified estimator returns [1,001,334, 1,001,666]
and admits a 166 ns limit. For cycle 3,004 alone it reports `Inconsistent`.

The [firmware patch](alumina-clock-inverse.patch) floors the
lower edge, clips it at zero and takes the ceiling of the upper edge.
A strictly negative upper numerator fails with `Range` before division,
since rounding −½ ns up would admit zero. Checked conversion also rejects
a ceiling beyond `u64::MAX`. The enclosure [1,001,333, 1,001,667] has
midpoint 1,001,500 and radius 167 ns. Retrying after `Uncertainty` at
166 ns succeeds at 167 ns. The singleton gives [1,001,333, 1,001,334].

From the CSGRS root, set `FIRMWARE` to a local Git checkout containing
the revision below. This example uses a disposable copy of each repository.
Inspect the first failure for all four clock tests and three passing
Q30 cases. The second run must pass both suites.

```sh
set -eu
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
mkdir "$scratch/csgrs"
git archive HEAD | tar -x -C "$scratch/csgrs"
fw="$scratch/alumina-firmware"
git clone --quiet --shared --no-checkout "$FIRMWARE" "$fw"
git -C "$fw" checkout --quiet --detach 9c874b2b8f9e10e7ab7fcbe6fe3d325add525fb7
export CARGO_TARGET_DIR="$scratch/target"
client="$scratch/csgrs/crates/hyperinterval/scripts/alumina_conformance.py"
if python3 "$client" --firmware "$fw" --clock --output "$scratch/before"; then
    exit 1
fi
git -C "$fw" apply "$scratch/csgrs/docs/research/alumina-clock-inverse.patch"
python3 "$client" --firmware "$fw" --clock --output "$scratch/after"
```

The [client](../../crates/hyperinterval/conformance/alumina_clock.rs)
round-trips each heartbeat through the wire codec and checks 3,927 ordered
point/span cases by integer inequalities at seven rates. A fourth test uses
3 MHz with 100 ppm drift. Two observations give scaled offsets
[−13,003,000, 3,000,000] and [−3,009,000, 13,006,000] in units of
10⁻⁷ cycles. Their intersection takes its lower edge from the second
observation and its upper edge from the first. For 153 ordered cycle
intervals, the client checks the adjacent nanosecond inequalities at
both rates, the midpoint, the uncertainty gate and a retry. It also
checks sample count, probe identity and staleness. Tightness refers to
the retained rectangular rate and offset envelope. Correlations between
rate and offset can narrow the set of feasible clocks.

All four clock tests failed before the patch on Rust 1.88. The local
Alumina Firmware branch `csgrs-clock-20261231` at
`5d721bb863175111ad00e299efd9db98c667b792` includes two firmware
regression tests. Its clock source SHA-256 is
`5e6b25c04ab45fd8d8075e5493a2d9cf967eb0855f0910c3985292069ea2afcf`.
Both external suites and all ten firmware clock tests passed on Rust
1.88 and 1.95. The Thumb check covers compilation. Controller deployment,
hardware timing and general drift qualification remain open.
