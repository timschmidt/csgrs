# Alumina measurement conformance client

This unpublished standalone package checks the exact arithmetic boundary between
Alumina's unit-bearing `BoundedMeasurement` and Hyperinterval. Keep `csgrs`,
`alumina-interface` and `alumina-firmware` beside each other. The path dependencies
in the lockfile do not pin those checkouts. The measurement tests use
Interface `16c9921743edf7615a5c727e6ab8dfa765dfa0d0` and firmware
`2d68e82b7341db7b747b20e4ad1455a4c1113a00`. The Interface revision
propagates curve failures and records signed arc bulges, typed solver replay
failures, ball signs with their certainty, and unresolved refinement requests.
The [audit record](../../../../docs/research/rustdoc-audit.part-6.md#release-lockfiles-and-oracle-archives-31-december-2026)
identifies the local branch and the archived patch against
`ef5061183e4ccb741bb0e85fda253d1921232170`.

From the CSGRS root:

```sh
cargo +1.95.0 test --locked --manifest-path crates/hyperinterval/conformance/alumina-measurements/Cargo.toml --features trace -- --nocapture
cargo +1.95.0 clippy --locked --manifest-path crates/hyperinterval/conformance/alumina-measurements/Cargo.toml --all-targets --all-features -- -D warnings
cargo +1.95.0 run --locked --release --manifest-path crates/hyperinterval/conformance/alumina-measurements/Cargo.toml --features probes --bin cost
cargo +1.95.0 run --locked --release --manifest-path crates/hyperinterval/conformance/alumina-measurements/Cargo.toml --features probes --bin probe -- 6
cargo +1.95.0 build --locked --release --manifest-path crates/hyperinterval/conformance/alumina-measurements/wasm/Cargo.toml --target wasm32-unknown-unknown
node crates/hyperinterval/conformance/alumina-measurements/wasm/check.mjs
```

The tests retain independent common-denominator expectations, both physical unit
types on acceptance and rejection, scalar endpoint replay and subsequent
arithmetic. The millimetre and second unit tags belong to the Interface types.
They are outside the scalar JSON payload. Large
rational fixtures supplement the small grid. Original-formula and public-wrapper
trace counts, certainty receipts and allocations are compared in separate fresh
processes, with cold and explicitly warmed inputs. Recreating an equal small
rational in the same process can reuse interned facts; it does not establish
equal cache conditions.

The `probes` feature enables native release binaries using Alumina Interface's
release settings. Keep this feature out of release test builds: tests unwind,
whereas the application probes abort. `cost` times
complete repeated construction and destruction with prepared inputs and reports
allocation calls/bytes. `probe` prints full exact endpoint text for a runtime
fixture index. Use matching source and build settings for before/after comparisons.
When overriding `CARGO_TARGET_DIR`, give this manifest a separate destination
from the primitive layout experiment. Both publish a native executable named
`cost` under the profile directory.

The Wasm runner compares both exact endpoints with independently reduced
BigInt ratios. The `measurement_word` export takes the same three arguments
as `measurement` and a fourth selector. Read each i64 result as unsigned.
Selector 0 returns 0 for success, 1 for a zero denominator, 2 for negative
uncertainty and 3 for any unexpected boundary failure. Zero denominator
takes precedence. On success, selector 1 returns the lower and upper sign
bits in positions 0 and 1 (set for negative). Selectors 2–5 give numerator
magnitude and positive denominator for the lower bound, then the upper.
Each read recomputes the exact measurement. Asking for a missing field
or using an unknown selector traps.

The original `measurement` export hashes the endpoint text and unit.
Zero denotes negative uncertainty, `u64::MAX` an invalid denominator
and `u64::MAX - 1` an unexpected error. The runner still checks the
digest and failure sentinels. Only the separate status distinguishes
a sentinel from a colliding result. Rebuild the guest before running
the updated verifier. It runs the cases in reverse order on a second
fresh instance and isolates invalid requests on disposable instances.
Supply the WASM path as its argument when using a custom Cargo target directory.
The original Python Fraction oracle and fuel observations live in the evidence archive.
The raw module includes binding imports from Interface's dependencies; the
measurement path must execute without calling them. This does not substitute for
an application browser, schedule-latency or whole-UI memory qualification.

Production migration decisions, adverse measurements and remaining gates are
recorded in `INTERVAL_REFACTOR_PROGRESS.md` and its referenced evidence records.
