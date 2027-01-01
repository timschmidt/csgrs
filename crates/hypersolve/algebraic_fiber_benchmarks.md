# Hypersolve Algebraic Fiber Benchmarks

These historical timings predate the per-interval root checks and
the image and component checks below. The `root` values sum the
reported distinct counts across iterations
and intervals. The two eight-interval totals alone cannot show whether
the right intervals contained the root. The `component` values count
numerator coefficients of rational factors or stored coefficients of
implicit factors.

Run `cargo bench -p hypersolve --bench algebraic_fiber` to replace the
table. The driver times the checks along with each operation. It checks
every interval count and requires the certified image `1 + z` both
locally and globally. It verifies each planted line or implicit quadratic
up to a nonzero scale, then multiplies it by each reported quotient to
recover both source equations before continuing with the residual pair.
These checks cover polynomial identities. Selecting real branches and
trimming them to a geometric domain require separate evidence.

Set `HYPERSOLVE_FIBER_BENCH_ITERATIONS` to a positive 32-bit
unsigned integer to override the default of 1000. Test runs and the
presence of `HYPERSOLVE_SKIP_BENCHMARK_REPORTS` suppress publication.

| Benchmark | Iterations | Total | Mean per iteration | Validation checksum |
| --- | ---: | ---: | ---: | --- |
| `algebraic_fiber_even_multiplicity` | 1000 | 0.015 s | 14.88 us | root=1000; refinement=4000 |
| `algebraic_fiber_eight_independent_intervals` | 1000 | 0.084 s | 84.01 us | root=4000 |
| `algebraic_fiber_eight_batched_intervals` | 1000 | 0.045 s | 44.77 us | root=4000 |
| `algebraic_common_fiber_degree_drop` | 1000 | 0.038 s | 38.31 us | root=1000; refinement=4000 |
| `algebraic_image_policy_zero_content` | 1000 | 0.005 s | 5.35 us | coefficient=2000 |
| `rational_quadratic_common_fiber_two_components` | 1000 | 0.104 s | 103.58 us | component=4000 |
| `implicit_quadratic_common_fiber` | 1000 | 0.058 s | 57.77 us | component=5000 |
| `implicit_quadratic_high_cofactor` | 1000 | 0.174 s | 174.15 us | component=7000 |
| `rational_repeated_cubic_common_fiber_three_components` | 1000 | 0.221 s | 221.11 us | component=6000 |
