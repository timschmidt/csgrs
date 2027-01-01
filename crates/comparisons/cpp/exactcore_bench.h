#ifndef EXACTCORE_HYPER_COMPARISON_BENCH_H
#define EXACTCORE_HYPER_COMPARISON_BENCH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ec_benchmark_fixture ec_benchmark_fixture;

/*
 * Construct one of the fixed-input native fixtures named by the Criterion
 * operation ID. Retain the fixed inputs until free. The loop can still
 * allocate working storage, including copies for destructive reduction.
 * Return null on an unknown ID, a null pointer or a caught setup failure.
 */
ec_benchmark_fixture *ec_benchmark_fixture_new(const char *operation_id);

/* Copy packed inputs for betweenness, planar line/segment, spatial
 * line/segment or plane (families 0 through 5). The operation selector
 * matches the corresponding oracle function. Count must equal the direct
 * query length in int64_t units. Planar selectors take four coordinates
 * for axis tests, six for point queries or betweenness and eight for
 * pairs. An unknown selector, incorrect length, missing required
 * line direction or zero plane normal returns null.
 * A sign, dimension or Boolean mismatch fails the retained loop. */
ec_benchmark_fixture *ec_benchmark_relation_new(int family, int operation,
                                                const int64_t *coordinates,
                                                size_t count, int expected);

/* Copy count entries (2 through 4) from each supplied vector. A null
 * right selects the left norm, otherwise compute the dot product. Reject
 * missing left, invalid count, nonfinite or reversed bounds and construction
 * failure with null. Each binary64 result must lie in [low, high]. */
ec_benchmark_fixture *ec_benchmark_vector_projection_new(size_t count, const int64_t *left,
                                                        const int64_t *right,
                                                        double low, double high);

/* Fixed real cases. Unary on 1/3 (0..18, fifth root), binary on
 * 7/3 and 5/11 (19..22), seventh power (23), pi and e (24..25),
 * sine sign (26), floor and ceiling of 7/3 (27..28). Targets must
 * be finite and the last three require exactly 1, 2 and 3. */
ec_benchmark_fixture *ec_benchmark_real_new(int operation, double expected);

/* Borrow GMP base-zero strings for setup. Add (0), subtract (1),
 * multiply (2), divide (3) and compare (7) require both operands.
 * Negate (4), absolute (5), reciprocal (6) and parts (8) require
 * null right. Expected is the fraction to match, including both
 * reduced parts for 8, or -1, 0 or 1 for 7. Invalid setup gives null.
 * Each iteration checks the raw answer before any normalization. */
ec_benchmark_fixture *ec_benchmark_rational_new(int operation,
                                                const char *left,
                                                const char *right,
                                                const char *expected);

/* Lend count NUL-terminated GMP base-zero rational strings for setup.
 * Add (0), subtract (1), multiply (2) and divide (3) require six entries
 * for left, right and expected Cartesian pairs, real components first.
 * Squared norm (4) needs three entries for the input pair and target.
 * Return null on invalid input, zero divisor or construction failure.
 * Each iteration compares every rational component exactly. */
ec_benchmark_fixture *ec_benchmark_complex_new(int operation, size_t count,
                                              const char *const *parts);

/* Copy count integers per operand and outputs expected entries.
 * Vectors have 2 to 4 entries. Squares have 9 or 16 in row order.
 * Add (0) and subtract (1) accept either. Cross (2) needs two triples.
 * Multiply (3), transpose (4) and determinant (5) require squares.
 * Pass null for right only for 4 and 5. Outputs equals count except
 * for 5, which has one output. Invalid inputs or exceptions give null.
 * Each iteration must project every entry to the specified integer. */
ec_benchmark_fixture *ec_benchmark_linear_new(int operation, size_t count,
                                             const int64_t *left, const int64_t *right,
                                             size_t outputs, const int32_t *expected);

/* Copy 9 or 16 row-major entries. Return null on malformed input or
 * construction failure. Each iteration normalizes the rational block
 * and fails on a zero divisor or a nonidentity product in either order. */
ec_benchmark_fixture *ec_benchmark_inverse_new(size_t count, const int64_t *values);

/* Fixed point queries against a planar line or segment (0, 1), or a
 * spatial point, line, segment or plane (2 through 5). Require a positive
 * rational squared target. Return null on invalid arguments or setup
 * failure. Every run checks the sign and square before consuming a value. */
ec_benchmark_fixture *ec_benchmark_distance_new(int operation, int numerator,
                                                int denominator);

/* Copy the same 12, 15 or 18 integers as ec_triangle3_relation.
 * The same support and clipping checks apply. Invalid input or failure
 * returns null. Each iteration must produce the expected Boolean. */
ec_benchmark_fixture *ec_benchmark_triangle_new(int operation,
                                                const int64_t *coordinates,
                                                size_t count, int expected);

/* Run the retained native operation `iterations` times. Zero iterations
 * perform no checks. Return 0 on completion, -1 for a null fixture or -2 on
 * an exception, including a failed result check in a checked workload. */
int ec_benchmark_fixture_run(ec_benchmark_fixture *fixture,
                             uint64_t iterations);

/* Destroy the fixture and its owned inputs. This cannot reclaim storage
 * lost within CORE operations such as polynomial pseudo-division. */
void ec_benchmark_fixture_free(ec_benchmark_fixture *fixture);

#ifdef __cplusplus
}
#endif

#endif
