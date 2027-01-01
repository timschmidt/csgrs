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
 * GMP base-zero inputs. Binary selectors are add (0), subtract (1),
 * multiply (2), divide (3). Unary selectors are negate (0), absolute
 * value (1), reciprocal (2). Invalid selectors give -1 before parsing.
 * Division by zero and reciprocal of zero give -3. Parts delivers
 * the signed numerator first and the positive denominator second.
 * Comparison returns -1, 0 or 1 in ascending order, -5 for caught
 * allocation failures and -2 for invalid input or other exceptions. */
int ec_rational_binary(int operation, const char *left, const char *right, OracleTextReceiver out);
int ec_rational_unary(int operation, const char *value, OracleTextReceiver out);
int ec_rational_compare(const char *left, const char *right);
int ec_rational_parts(const char *value, OracleTextReceiver out);

/* Publish one finite binary64 approximation on success only. Invalid
 * selector or null output -1, real domain or signed long range -2,
 * bad rational or exception -4, allocation -5, nonfinite -7. Keep
 * exponents small because CORE builds a linear product. */
int ec_expr_unary_projection(int operation, const char *value, uint32_t degree, double *out);
int ec_expr_binary_projection(int operation, const char *left, const char *right, double *out);
int ec_expr_power_projection(const char *base, int64_t exponent, double *out);
int ec_expr_constant_projection(int operation, double *out);
/* Sign -1, 0 or 1. Invalid selector or domain -2, unproved zero -3,
 * parsing or exception -4, allocation -5. */
int ec_expr_sign_unary(int operation, const char *value, uint32_t degree);
/* Decimal floor (0) or ceiling (1). Other selectors give -1. */
int ec_expr_round(int operation, const char *value, OracleTextReceiver out);

/* Read real and imaginary rational components in that order. Binary
 * selectors are add (0), subtract (1), multiply (2) and divide (3).
 * Reject other selectors before parsing (-1). Division by 0 + 0i gives
 * -3 after parsing. Publish both components together. Squared norm
 * publishes one rational sum of squares without a square root. */
int ec_complex_binary(int operation, const char *ar, const char *ai, const char *br, const char *bi,
                      OracleTextReceiver out);
int ec_complex_norm_squared(const char *real, const char *imag, OracleTextReceiver out);

/* Binary64 observations only. Dimensions count vector entries or the
 * order of a row-major square. For positive dimensions lend complete,
 * disjoint input and output ranges through return (inputs may alias
 * each other). Zero-length arrays may be null. Scalar outputs are
 * required even for dimension zero. Status zero commits the output.
 * Discard outputs on invalid arguments (-1), native exception (-4),
 * caught allocation failure (-5), unsupported dimension (-6) or
 * nonfinite projection (-7). Vector selectors are add (0) and subtract
 * (1). Matrix selectors also include multiplication (2). */
int ec_vector_dot_projection(size_t count, const int64_t *left, const int64_t *right, double *out);
int ec_vector_binary_projection(int operation, size_t count, const int64_t *left,
                                const int64_t *right, double *out);
/* All three buffers must hold exactly count entries. Only 3 is valid. */
int ec_vector_cross3_projection(size_t count, const int64_t *left, const int64_t *right, double *out);
/* Sum squares exactly without a recursive expression chain. Counts above
 * UINT32_MAX return -6 before access. Only the final root is projected. */
int ec_vector_norm_projection(size_t count, const int64_t *values, double *out);
int ec_matrix_binary_projection(int operation, size_t order, const int64_t *left,
                                const int64_t *right, double *out);
int ec_matrix_transpose_projection(size_t order, const int64_t *values, double *out);
/* Raw CORE Bareiss reports. Column pivots can invalidate either result.
 * The inverse routine returns a scalar and an unscaled block. A zero
 * scalar does not prove singularity or identify a valid adjugate. */
int ec_bareiss_determinant_projection(size_t order, const int64_t *values, double *out);
/* Also write one exact check, including for the empty identity. Zero
 * means no divisor, 1 a failed inverse product, 2 both products equal
 * identity after rational normalization. Neither projected output is
 * normalized. A verified inverse does not certify the determinant.
 * A nonfinite projection returns -7 before verification. Discard the
 * entire block on failure, even if a prefix was already written. */
int ec_bareiss_inverse_projection(size_t order, const int64_t *values,
                                  double *reported_determinant, double *block,
                                  int *inverse_check);

/* Supply exactly six integers for ABC in XY, twelve for ABCD in XYZ
 * or eight for the oriented circle ABC and query D in XY. Orientation
 * and incircle return signs (-1, 0, 1). Incircle rejects collinear ABC
 * with -3. Determinants project twice the signed area or six times the
 * signed volume into a separate double only on success (status 0).
 * Failures are malformed arguments (-2), native exception (-4), caught
 * allocation failure (-5) or nonfinite projection (-7). */
int ec_orientation2(size_t count, const int64_t *coordinates);
int ec_determinant2_projection(size_t count, const int64_t *coordinates, double *out);
/* Six coordinates A, B, C. Strict betweenness returns a Boolean,
 * with the same argument and exception failures as the relations below. */
int ec_between2(size_t count, const int64_t *coordinates);
/* Borrow exactly count int64_t coordinates in XY order through return.
 * The line selectors are orientation (0, six coordinates, left = -1),
 * contains (1, six), parallel (2, eight), reported dimension (3, eight),
 * coincident (4, eight), vertical (5, four) and horizontal (6, four).
 * The segment selectors are contains (0, six), reported dimension (1,
 * eight), coincident (2, eight) and parallel (3, eight).
 * Boolean reports are 0 or 1. Dimensions range from -1 through 1.
 * CORE can report -1 for coincident lines or 1 for singleton contacts.
 * All three queries reject invalid pointers, counts or selectors (-2)
 * and missing directions (-3). Lines and segment parallelism require
 * distinct endpoints. Native exception or unexpected object gives -4,
 * caught allocation failure -5 and nonfinite projection -7. */
int ec_line2_relation(int operation, size_t count, const int64_t *coordinates);
int ec_segment2_relation(int operation, size_t count, const int64_t *coordinates);
/* Supply eight coordinates and two separate writable doubles. Only a
 * unique point (0) writes the finite, possibly rounded XY pair.
 * Distinct parallels (1) and coincident lines (2) leave it untouched.
 * An unresolved coordinate interval spanning zero returns -8. */
int ec_line2_intersection_projection(size_t count, const int64_t *coordinates, double *output);
int ec_incircle2(size_t count, const int64_t *coordinates);
/* Planar metrics take consecutive XY pairs. Counts are numbers of
 * coordinates. Supply four for two points, center and point or two
 * centers. Supply six for center then endpoints, or endpoints then
 * query point. A singleton segment uses point distance.
 * The line gap sign is 0 for contact or crossing, 1 for separation.
 * The segment sign compares minimum distance to radius (-1, 0, 1).
 * Projections write one finite double only on success (0). Point
 * excess subtracts the radius, disk gap clamps overlap to zero.
 * Invalid pointer/count gives -2, negative radius or collapsed line
 * -3, exception -4, caught allocation failure -5, nonfinite value -7 and unresolved
 * nearest-even rounding after refinement -8. */
int ec_disk2_line_gap_sign(int64_t radius, size_t count, const int64_t *coordinates);
int ec_circle2_segment_excess_sign(int64_t radius, size_t count, const int64_t *coordinates);
int ec_circle2_point_excess_projection(int64_t radius, size_t count,
                                       const int64_t *coordinates, double *out);
int ec_disk2_gap_projection(int64_t first_radius, int64_t second_radius,
                            size_t count, const int64_t *coordinates, double *out);
int ec_point2_distance_projection(size_t count, const int64_t *coordinates, double *out);
int ec_line2_point_distance_projection(size_t count, const int64_t *coordinates, double *out);
int ec_segment2_point_distance_projection(size_t count, const int64_t *coordinates, double *out);

/* See the orientation and determinant contract above. The three rows
 * of the determinant are A-D, B-D and C-D, in that order. */
int ec_orientation3(size_t count, const int64_t *coordinates);
int ec_determinant3_projection(size_t count, const int64_t *coordinates, double *out);
/* Consecutive XYZ triples. Count is the exact number of integers.
 * Line AB with C (9) tests membership (0). With CD (12) test
 * parallelism (1), skew (2), dimension (3) or coincidence (4).
 * Segment AB with C (9) tests membership (0). With CD (12) test
 * dimension (1), coincidence (2) or coplanarity (3).
 * Plane ABC with D (12) tests membership (0) or side (1). With
 * line DE (15), test containment (2) or dimension (3). With segment
 * DE (15), test containment (4) or dimension (5). With plane DEF
 * (18), test parallelism (6) or dimension (7).
 * Booleans are 0 or 1. A side can also be -1. Native dimensions
 * range from -1 to 2 and can misreport singletons or plane pairs.
 * Invalid pointer/count/selector -2, zero direction or normal -3,
 * exception -4, caught allocation failure -5.
 * Distances take two points (6), endpoints then query (9), or
 * plane triple then query (12). Singleton segments use their sole
 * point. Only status 0 writes a finite double. Nonfinite projection
 * gives -7 and unresolved nearest-even rounding gives -8. */
int ec_line3_relation(int operation, size_t count, const int64_t *coordinates);
int ec_segment3_relation(int operation, size_t count, const int64_t *coordinates);
int ec_plane3_relation(int operation, size_t count, const int64_t *coordinates);
int ec_point3_distance_projection(size_t count, const int64_t *coordinates, double *out);
int ec_line3_point_distance_projection(size_t count, const int64_t *coordinates, double *out);
int ec_segment3_point_distance_projection(size_t count, const int64_t *coordinates, double *out);
int ec_plane3_point_distance_projection(size_t count, const int64_t *coordinates, double *out);
/* Triangle ABC requires a nonzero normal. Pass exactly 12 integers with D
 * for coplanarity (0), native containment (1), finite edge (2) or strict
 * interior (3, coplanar D only). Pass 15 with segment DE (4) or line DE
 * (5, distinct endpoints), 18 with proper triangle DEF (6).
 * Returns native 0/1 or -2 for malformed input, -3 for invalid geometry,
 * -4 for exception, -5 for allocation failure, -9 if an edge of ABC lies
 * in the plane of DEF (unsafe native clipping). CORE can report false
 * hits and leaks intersection objects during some triangle pair queries. */
int ec_triangle3_relation(int operation, size_t count, const int64_t *coordinates);

/* Borrow nonempty integer coefficient arrays in ascending order.
 * Discard trailing zeros before construction. Null/empty -1, caught
 * exception -4, bad_alloc -5, excessive count or degree arithmetic -6.
 * Use small fixtures. CORE can leak storage during pseudo-division. */
int ec_polynomial_eval(const int64_t *coefficients, size_t coefficient_count, int64_t x, OracleTextReceiver out);
/* Add (0), subtract (1), multiply (2), pseudo-remainder (3, native
 * scale, zero divisor -3) or left-after-right composition (4). */
int ec_polynomial_binary_eval(int operation, const int64_t *left, size_t left_count,
                              const int64_t *right, size_t right_count, int64_t x,
                              OracleTextReceiver out);
int ec_polynomial_derivative_eval(const int64_t *coefficients, size_t coefficient_count,
                                  uint32_t order, int64_t x, OracleTextReceiver out);
int ec_polynomial_resultant(const int64_t *left, size_t left_count,
                            const int64_t *right, size_t right_count, OracleTextReceiver out);
int ec_polynomial_discriminant(const int64_t *coefficients, size_t coefficient_count,
                               OracleTextReceiver out);
/* On success write -1 for the zero polynomial, otherwise its degree.
 * No output on failure. The square-free query uses the mutated value. */
int ec_polynomial_gcd_degree(const int64_t *left, size_t left_count,
                             const int64_t *right, size_t right_count, int *degree);
int ec_polynomial_square_free_degree(const int64_t *coefficients, size_t coefficient_count,
                                     int *degree);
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

/* Each grid supplies x_count * y_count integers, y varying fastest.
 * For the resultant eliminate x (0) or y (1). Other selectors give -1.
 * Both choices build rows in the eliminated power and call CORE resY
 * before specializing the retained variable. Neither axis negates the
 * equations. The returned integer is the native signed observation. */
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
