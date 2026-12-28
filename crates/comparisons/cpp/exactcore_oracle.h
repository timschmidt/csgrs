#ifndef EXACTCORE_HYPER_COMPARISON_ORACLE_H
#define EXACTCORE_HYPER_COMPARISON_ORACLE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A text query lends one complete decimal result or two together to
 * receive exactly once on success. Lengths exclude the terminators.
 * A null second pointer and zero length mean a single result. Copy
 * during the call. Do not throw, reenter, or retain either pointer.
 * Return zero to accept, or a failure status that the query propagates.
 * Both context and receive are required. */
typedef struct {
    void *context;
    int (*receive)(void *context, const char *first, size_t first_len,
                   const char *second, size_t second_len);
} OracleTextReceiver;

/* Text queries return zero on success. Errors include invalid arguments
 * (-1), invalid fractions or other exceptions (-4), caught allocation
 * failures (-5) and unrepresentable lengths (-6). Use live NUL-terminated
 * GMP base-zero inputs. Comparison uses -2 for exceptions, preserving
 * -1 for strictly less. */
int ec_rational_binary(int operation, const char *left, const char *right, OracleTextReceiver out);
int ec_rational_unary(int operation, const char *value, OracleTextReceiver out);
int ec_rational_compare(const char *left, const char *right);
int ec_rational_parts(const char *value, OracleTextReceiver out);

/* Binary64 observations use NaN for invalid text, real domain errors and
 * caught exceptions. Power parses both arguments and requires an absolute
 * exponent representable in long. Keep exponents small for CORE's product. */
double ec_expr_unary(int operation, const char *value, uint32_t root_degree);
double ec_expr_binary(int operation, const char *left, const char *right, int64_t integer_parameter);
double ec_expr_constant(int operation);
/* Rational input. Return -1, 0 or 1, -2 on invalid input or
   exception, and -3 for a native zero without an exact zero witness. */
int ec_expr_sign_unary(int operation, const char *value, uint32_t root_degree);
int ec_expr_floor_ceil(int operation, const char *value, OracleTextReceiver out);

int ec_complex_binary(int operation, const char *ar, const char *ai, const char *br, const char *bi,
                      OracleTextReceiver out);
int ec_complex_norm_squared(const char *real, const char *imag, OracleTextReceiver out);

double ec_vector_dot(uint32_t dimension, const int64_t *left, const int64_t *right);
int ec_vector_binary(int operation, uint32_t dimension, const int64_t *left, const int64_t *right, double *out);
int ec_vector_cross3(const int64_t *left, const int64_t *right, double *out);
double ec_vector_norm(uint32_t dimension, const int64_t *values);
double ec_matrix_determinant(uint32_t dimension, const int64_t *row_major);
int ec_matrix_binary(int operation, uint32_t dimension, const int64_t *left, const int64_t *right, double *out);
int ec_matrix_transpose(uint32_t dimension, const int64_t *values, double *out);
int ec_matrix_adjugate(uint32_t dimension, const int64_t *values, double *determinant, double *out);

int ec_orientation2(const int64_t *coordinates);
double ec_area2(const int64_t *coordinates);
int ec_between2(const int64_t *coordinates);
int ec_line2_relation(int operation, const int64_t *coordinates);
int ec_line2_intersection(const int64_t *coordinates, double *output);
int ec_segment2_relation(int operation, const int64_t *coordinates);
int ec_incircle2(const int64_t *coordinates);
int ec_circle2_relation(int operation, int64_t radius, const int64_t *coordinates);
double ec_circle2_distance(int operation, int64_t first_radius, int64_t second_radius,
                           const int64_t *coordinates);
double ec_point2_distance(const int64_t *coordinates);
double ec_line2_point_distance(const int64_t *coordinates);
double ec_segment2_point_distance(const int64_t *coordinates);

int ec_orientation3(const int64_t *coordinates);
double ec_volume3(const int64_t *coordinates);
int ec_line3_relation(int operation, const int64_t *coordinates);
int ec_segment3_relation(int operation, const int64_t *coordinates);
int ec_plane3_relation(int operation, const int64_t *coordinates);
double ec_point3_distance(const int64_t *coordinates);
double ec_line3_point_distance(const int64_t *coordinates);
double ec_segment3_point_distance(const int64_t *coordinates);
double ec_plane3_point_distance(const int64_t *coordinates);
int ec_triangle3_relation(int operation, const int64_t *coordinates);

int ec_polynomial_eval(const int64_t *coefficients, size_t coefficient_count, int64_t x, OracleTextReceiver out);
/* Selector 3 uses CORE's reduction scale. Reject a zero divisor with -3. */
int ec_polynomial_binary_eval(int operation, const int64_t *left, size_t left_count,
                              const int64_t *right, size_t right_count, int64_t x,
                              OracleTextReceiver out);
int ec_polynomial_derivative_eval(const int64_t *coefficients, size_t coefficient_count,
                                  uint32_t order, int64_t x, OracleTextReceiver out);
int ec_polynomial_resultant(const int64_t *left, size_t left_count,
                            const int64_t *right, size_t right_count, OracleTextReceiver out);
int ec_polynomial_discriminant(const int64_t *coefficients, size_t coefficient_count,
                               OracleTextReceiver out);
int ec_polynomial_gcd_degree(const int64_t *left, size_t left_count,
                             const int64_t *right, size_t right_count);
int ec_polynomial_square_free_degree(const int64_t *coefficients, size_t coefficient_count);
/* Sturm queries borrow 1..INT_MAX ascending signed coefficients. Counts
 * include both integer endpoints. The zero polynomial has one distinct root
 * on a singleton and infinitely many (-7) on any larger domain. Negative
 * statuses indicate invalid arguments (-1), inconsistent native output (-2),
 * reservation refusal (-3), other exception (-4), bad_alloc (-5), or a
 * size outside the bridge domain (-6). */
int ec_polynomial_root_count(const int64_t *coefficients, size_t coefficient_count);
int ec_polynomial_root_count_interval(const int64_t *coefficients, size_t coefficient_count,
                                      int64_t lower, int64_t upper);
/* Project CORE endpoints to binary64, with no enclosure or separation
 * guarantee. For nonempty results call reserve once for the final pair count.
 * On success it sets *out to writable, disjoint storage valid through return.
 * It must not throw or reenter. Discard all pairs on any nonzero status,
 * including callback failure (255 for a caught Rust panic) or infinity (-7).
 * Returns zero on success, including when no pairs were needed. */
int ec_polynomial_root_interval_projections(
    const int64_t *coefficients, size_t coefficient_count,
    int (*reserve)(void *context, size_t count, double (**out)[2]), void *context);

int ec_bivariate_eval(const int64_t *coefficients, size_t x_count, size_t y_count,
                      int64_t x, int64_t y, OracleTextReceiver out);
int ec_bivariate_resultant(int eliminate_y, const int64_t *left, const int64_t *right,
                           size_t x_count, size_t y_count, int64_t retained_value,
                           OracleTextReceiver out);

/* Borrow point_count consecutive XY pairs. Enumerate noncollinear triples
 * with an empty open circumdisk in lexicographic index order. For a nonempty
 * result call receive(context, indices, index_count) once and return its status.
 * Each consecutive group of three indices names one triple. The receiver
 * must not retain the pointer, throw, or reenter the oracle. Empty results
 * return zero without calling receive. Require nonnull receive and context,
 * and nonnull xy for nonempty input. Status -1 means a missing argument,
 * -6 an unrepresentable size or index, -5 a caught allocation failure,
 * and -4 another native exception. */
int ec_empty_circle_triples(const int64_t *xy, size_t point_count,
                             int (*receive)(void *, const uint32_t *, size_t),
                             void *context);

#ifdef __cplusplus
}
#endif

#endif
