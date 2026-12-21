# Validated dynamics comparison

This standalone benchmark compares Hyperdynamics with CAPD::DynSys on the same
finite IVP, endpoint and whole-horizon tube contract. CAPD is an external process;
it is not a Hyper stack dependency or a replacement for its exact source/proof
receipts. No third-party implementation is vendored here.

The short tier has eight fields, each with a point and a box initial state. The
original four are `x'=2`, `x'=x`, `x'=x²`, and `(x',y')=(y,-x)`, starting at
`1` or `(1,0)`. The additions are `x'=t*x`, `x'=1-8t`,
`(x',y',z')=(y,t*z,0)` starting at `(1,0,1)`, and `(x',y')=(-x,-8y)` starting
at `(1,1)`. Every box adds independent coordinate uncertainty `[-2^-10,2^-10]`.
The horizon is exactly `[0,1/4]`. All input values have identical exact meanings
in both backends. The two-rate case exercises different decay scales; it is not
a general stiff-system qualification.

A long-horizon tier adds `oscillator_long`, `(x',y')=(y,-x)` from `(1,0)` to
`t=8` with step cap `1/8`, and `riccati_long`, `x'=x²` from `1` to `t=1/2` with
step cap `1/16`, each as a point and a box. Eight exceeds a full turn, so the
box wrapping effect is exercised and both rotation coordinates must reach the
initial modulus. The long tier keeps the endpoint width limit `1/64` and uses a
whole-tube width limit of `4`.

Success requires the complete certified horizon, an endpoint enclosure of width
at most `1/64` per coordinate, and a whole-horizon tube hull of width at most `1`
(`4` for the long tier) per coordinate. The retained native trajectory certificates supply the tube;
sampling is not used. `validate.py` checks every output against independent
rational analytic bounds. Exponential uses its positive series and a geometric
tail bound; sine/cosine use alternating-series bounds; Riccati has an exact
rational solution. Oscillator extrema over the complete initial rectangle and
time interval are checked, including the interior maximum of the first coordinate.
Square-root bounds for that extremum use integer square roots with exact rational
verification. The time-dependent growth uses `exp(t²/2)`, and decay uses
reciprocal positive-exponential bounds. The turnaround field has its maximum
at `t=1/8`; the uncertain three-dimensional field has an algebraic interior
minimum. Their tubes must cover those extrema. Every actual endpoint and tube
width is recorded.

Hyperdynamics uses prepared order 3 with the existing default enclosure policy
and the default Taylor-mode recurrence step coefficients (since 26 November;
the 15 November record used the stage formulas).
The original sixteen cases use Cartesian whole-horizon evolution. The long tier
uses correlated affine-noise evolution with `FlowNoiseEvolutionOptions::default()`
(since 27 November, `Adaptive` endpoint remainders):
up to 16 noise columns, policy-grid rounding and a 16-bit relative column cutoff.
Each Hyperdynamics record reports its `method`, Taylor order and
`configuration` from the retained evolution. The selected coefficient
method allows a fallback to stage formulas. The adaptive remainder can
choose different bounds per model. These settings describe the requested
algorithms without counting which paths the individual steps took.
CAPD uses order 12, `IOdeSolver`, `C0Rect2Set`, and an interval `SolutionCurve`.
Both cap a step at `1/16`, except for the two-rate case (`1/64`) and the long
oscillator (`1/8`). These are explicit configurations, not a claim of
optimal tuning or identical internal algorithms. Both must pass the same quality
limits; stronger output is reported rather than rounded to the limit.
CAPD's `TimeMap` replaces its solver's maximum-step setting, so its adapter
advances through exact checkpoints at the prescribed step cap. Both adapters check every retained
piece duration, and the independent validator checks the published time domains.

`reuse` excludes source parsing/compilation and solver/coefficient preparation.
`fresh` includes those costs. Both include integration, retained native evidence,
materialized endpoint/tube output, and destruction of that evidence/output.
The full Hyperdynamics source and rejected-attempt receipts remain in the report;
CAPD retains its native solution-curve certificate. These are different evidence
and resource APIs. Serialization and the independent oracle run outside timed
loops. Eight warmups precede each mode. After each mode, Hyperdynamics compares newly generated certificate records for
fresh and reused preparation, and CAPD compares endpoint and tube bounds.
The runner compares the parsed preflight certificate records with those from
each measurement block. Individual timed iterations discard their outputs.

The adapters emit exact dyadic triples or exact IEEE hexadecimal endpoints.
The Python oracle checks integer dyadic mantissas and exponents, including
their JSON types. It decodes hexadecimal endpoints into exact rationals and
requires each to be representable as a finite binary64 value. The comparison
runner checks the solver identity of every certificate against its producing
adapter. Validation also checks the declared Taylor order and encoding for
each known adapter and the Hyperdynamics evolution method for each case.
Each transcript must name a single producer. Repeated JSON fields invalidate
the record, including repeated settings within a configuration.

The runner checks the Hyperdynamics settings in every preflight and timed
block. It checks the case's exact step cap, the 256-step limit, 16 halvings
and four expansions, the coefficient method and the long tier's noise
options. The integration grid exponent is −64. The policy allows 1,000,000
graph entries per stage, 100,000,000 graph work units, 16,384 scalar bits per
stage and 10¹² scalar work units. Both consumed counts must be positive
integers within their respective budgets for these nonempty horizons.

Run `python3 scripts/validated-dynamics/validate.py TRANSCRIPT` for an
independent analytic check. A complete twenty-case Hyperdynamics transcript
without configuration records receives a historical-data warning. It cannot
qualify a current campaign. Mixing old and new records fails either check.

Graph/scalar work counters describe Hyperdynamics integration only. They exclude
preparation and the separate tube-publication budget. CAPD has no equivalent
counters in this adapter. Neither counters nor the runner timeout are a universal
memory/total-work bound. Builds and preflight adapter processes have a 600-second timeout.
`--block-timeout` sets the measurement-block timeout; the long tier needs about 40 minutes per
Hyperdynamics block at 100 iterations and 5 samples. Failures are not
included as successful timing samples. No allocation comparison is implied.

## Build and run

Use Rust 1.95.0, Python 3 with assertions enabled, GCC with C++17, CMake, and Linux
`taskset`/`setarch`. Choose an output directory that does not already exist.
Build the official [CAPD repository](https://github.com/CAPDGroup/CAPD) at commit
`37057e5899bccaa6cd5701057b7e6ea5e232ef8b` (version 6.1.0):

```sh
cmake -S "$CAPD_SOURCE" -B "$CAPD_BUILD" \
  -DCMAKE_BUILD_TYPE=Release -DCAPD_INTERVAL_TYPE=NATIVE -DCAPD_BUILD_TESTS=ON
cmake --build "$CAPD_BUILD" --parallel 20
ctest --test-dir "$CAPD_BUILD" --output-on-failure --parallel 20
```

The upstream tests require Boost headers and `unit_test_framework`. The recorded
run used Debian packages extracted into a local directory and explicit
`BOOST_ROOT`/`BOOST_LIBRARYDIR`; it did not install system packages. CMake 3.31
also used `CMAKE_POLICY_DEFAULT_CMP0167=OLD`, `CMAKE_POLICY_DEFAULT_CMP0144=NEW`,
`Boost_NO_SYSTEM_PATHS=ON`, and `Boost_NO_BOOST_CMAKE=ON`. The evidence records
exact commands and package hashes. Follow the upstream build documentation for
other environments; do not disable the tests to hide failures.

From the CSGRS root:

```sh
python3 scripts/validated-dynamics/run.py \
  --capd-source "$CAPD_SOURCE" --capd-build "$CAPD_BUILD" \
  --cargo-target "$COMPARISON_TARGET" --output "$COMPARISON_OUTPUT" \
  --iterations 100 --samples 5 --block-timeout 4000
python3 -m unittest discover -s scripts/validated-dynamics -p 'test_*.py'
python3 scripts/validated-dynamics/check_rejections.py \
  "$COMPARISON_OUTPUT/hyperdynamics-preflight.log"
cargo +1.95.0 clippy --locked --manifest-path scripts/validated-dynamics/Cargo.toml \
  --all-targets -- -D warnings
```

The runner keeps CAPD's required `-frounding-math` and native interval definition,
uses external headers as system headers, and compiles the adapter with warnings
denied. Separate processes isolate CAPD's rounding environment. It pins one CPU,
disables ASLR, and runs Hyperdynamics/CAPD/CAPD/Hyperdynamics blocks. Each block
validates the complete twenty-case corpus before accepting its samples, then
requires every case/mode/sample exactly once with the configured iteration count.
Optimized Python is rejected because it would disable assertion checks. Avoid other workloads
during measurement. The runner records compiler versions, source/binary hashes,
CPU information, affinity, commands, raw samples and exact certificate transcripts.

Run the adapter argument and oracle regressions from this directory with
`CAPD_COMPARISON_BIN="$CARGO_TARGET_DIR/capd-comparison" python3 -B -m unittest test_runner test_validate`.
Supply the absolute path to the built CAPD executable. The argument test checks
that malformed and out-of-range counts fail before integration starts.

This small corpus does not establish broad competitiveness, long-time stability,
stiff-system behavior, high-degree symbolic support, or equal replay interfaces.
See the [recorded comparison](../../docs/research/validated-dynamics-comparison.md).
