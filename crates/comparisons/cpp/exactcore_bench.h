#ifndef EXACTCORE_HYPER_COMPARISON_BENCH_H
#define EXACTCORE_HYPER_COMPARISON_BENCH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ec_benchmark_fixture ec_benchmark_fixture;

/*
 * Construct one of the fixed-input native fixtures named by the Criterion
 * operation ID. All parsing and exactCore input-object construction happens
 * here, outside the measured loop.
 */
ec_benchmark_fixture *ec_benchmark_fixture_new(const char *operation_id);

/* Copy 18 integers (A through F) for the named spatial triangle cases.
 * The operation numbers match ec_triangle3_relation. Each iteration must
 * produce the expected Boolean, or the run returns a failure status. */
ec_benchmark_fixture *ec_benchmark_triangle_new(int operation,
                                                const int64_t *coordinates,
                                                int expected);

/* Run the retained native operation `iterations` times. */
int ec_benchmark_fixture_run(ec_benchmark_fixture *fixture,
                             uint64_t iterations);

/* Destroy a retained fixture and all exactCore objects it owns. */
void ec_benchmark_fixture_free(ec_benchmark_fixture *fixture);

#ifdef __cplusplus
}
#endif

#endif
