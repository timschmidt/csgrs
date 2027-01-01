// Isolate operator new interposition from the Rust test runner and from
// the memory profiler. The integer fixture must deliver every digit.
#include "exactcore_oracle.h"
#include "exactcore_bench.h"
#include <cassert>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <new>
#include <limits>

static std::ptrdiff_t live_arrays = 0;
static int remaining = -1;

void *operator new(std::size_t size) {
    if (remaining >= 0 && remaining-- == 0) throw std::bad_alloc();
    if (void *p = std::malloc(size ? size : 1)) return p;
    throw std::bad_alloc();
}

void operator delete(void *p) noexcept { std::free(p); }
// Cover the temporary GMP character arrays as well. Providing both pairs
// keeps the separate memory profiler object out of this executable.
void *operator new[](std::size_t size) {
    void *p = ::operator new(size);
    ++live_arrays;
    return p;
}
void operator delete[](void *p) noexcept {
    if (p) --live_arrays;
    ::operator delete(p);
}

struct Expected {
    const char *first;
    const char *second;
    int calls;
    int status;
};

extern "C" int check(void *context, const char *first, std::size_t first_len,
                     const char *second, std::size_t second_len) {
    Expected &expected = *static_cast<Expected *>(context);
    ++expected.calls;
    assert(expected.calls == 1);
    assert(first && first_len == std::strlen(expected.first));
    assert(std::memcmp(first, expected.first, first_len) == 0);
    if (expected.second) {
        assert(second && second_len == std::strlen(expected.second));
        assert(std::memcmp(second, expected.second, second_len) == 0);
    } else {
        assert(!second && second_len == 0);
    }
    return expected.status;
}

int main() {
    // Stream growth previously lost all but 15 or 512 of these 1000 digits.
    char text[1001];
    std::memset(text, '7', 1000);
    text[1000] = 0;
    Expected expected = {text, nullptr, 0, 0};
    OracleTextReceiver out = {&expected, check};
    int failures = 0;
    for (int i = 0; i < 32; ++i) {
        remaining = i;
        const int status = ec_rational_unary(1, text, out);
        remaining = -1;
        if (status == 0) {
            assert(expected.calls == 1);
            break;
        }
        assert(status == -5 && expected.calls == 0);
        ++failures;
    }
    assert(failures > 0 && expected.calls == 1);

    // Selectors are checked before input conversion. A refusal in
    // comparison must be distinguishable from invalid text or ordering.
    expected.calls = 0;
    double observation = 91;
    assert(ec_expr_round(2, "7/3", out) == -1);
    assert(ec_expr_round(-1, nullptr, out) == -1 && expected.calls == 0);
    assert(ec_expr_unary_projection(19, nullptr, 0, &observation) == -1);
    assert(ec_expr_unary_projection(2, "-1", 0, &observation) == -2);
    assert(ec_expr_binary_projection(4, "2", nullptr, &observation) == -1);
    assert(ec_expr_binary_projection(3, "1", "0", &observation) == -2);
    assert(ec_expr_power_projection("1", INT64_MIN, &observation) == -2);
    assert(ec_expr_constant_projection(2, &observation) == -1);
    assert(ec_expr_constant_projection(0, nullptr) == -1);
    assert(ec_expr_sign_unary(-1, "1", 0) == -2);
    assert(ec_expr_unary_projection(1, text, 0, &observation) == -7);
    remaining = 0;
    assert(ec_expr_binary_projection(0, "bad", "1", &observation) == -5);
    remaining = -1;
    assert(observation == 91);
    assert(ec_expr_binary_projection(0, "2", "1", &observation) == 0 && observation == 3);
    assert(!ec_benchmark_real_new(-1, 0) && !ec_benchmark_real_new(29, 0));
    assert(!ec_benchmark_real_new(0, std::numeric_limits<double>::quiet_NaN()));
    assert(!ec_benchmark_real_new(27, 2.5));
    assert(ec_rational_binary(4, nullptr, "1", out) == -1);
    assert(ec_rational_unary(-1, "bad", out) == -1);
    assert(ec_rational_binary(3, "1", "0/7", out) == -3);
    assert(ec_rational_unary(2, "0/7", out) == -3);
    assert(ec_rational_unary(2, "1/0", out) == -4);
    assert(expected.calls == 0);
    assert(ec_rational_compare(nullptr, "1") == -2);
    for (int i = 0; i < 2; ++i) {
        remaining = i;
        assert(ec_rational_compare("1", "2") == -5 && remaining == -1);
        assert(ec_rational_compare("1", "2") == -1);
        assert(ec_rational_compare("1", "2/2") == 0);
        assert(ec_rational_compare("2", "1") == 1);
    }
    // Force failures when either argument or the result is being built.
    // For parts, both formatted values must survive a successful retry.
    for (int op = 0; op < 2; ++op) {
        expected = {text, op == 0 ? nullptr : "1", 0, 0};
        failures = 0;
        for (int i = 0; i < 32; ++i) {
            remaining = i;
            const int status = op == 0 ? ec_rational_binary(3, text, "1", out)
                                       : ec_rational_parts(text, out);
            remaining = -1;
            if (status == 0) break;
            assert(status == -5 && expected.calls == 0);
            ++failures;
        }
        assert(failures > 0 && expected.calls == 1);
    }

    // Refusals apply to both components. Retrying must deliver both again.
    expected = {"3", "1009", 0, 255};
    assert(ec_rational_parts("3/1009", out) == 255 && expected.calls == 1);
    expected = {"3", "1000", 0, -5};
    assert(ec_complex_binary(0, "1", "999", "2", "1", out) == -5 && expected.calls == 1);
    expected.calls = expected.status = 0;
    assert(ec_complex_binary(0, "1", "999", "2", "1", out) == 0 && expected.calls == 1);
    // Bad selectors never parse input. Invalid components and zero
    // divisors must not send either half of a pair to the receiver.
    expected.calls = 0;
    assert(ec_complex_binary(4, "invalid", "2", "3", "4", out) == -1);
    assert(ec_complex_binary(-1, nullptr, nullptr, nullptr, nullptr, out) == -1);
    assert(ec_complex_binary(1, "1", "2", nullptr, "4", out) == -4);
    assert(ec_complex_binary(3, "1", "2", "0", "0/2", out) == -3);
    assert(ec_complex_binary(3, "1", "2", "0", "1/0", out) == -4);
    assert(ec_complex_norm_squared("2", nullptr, out) == -4);
    assert(expected.calls == 0);
    // Refuse every successive allocation, including the second render.
    // Only a retry that delivers both complete decimal strings can pass.
    for (int op = 0; op < 4; ++op) {
        expected = {text, text, 0, 0};
        failures = 0;
        for (int i = 0; i < 64; ++i) {
            remaining = i;
            const int status = ec_complex_binary(op, text, text, op < 2 ? "0" : "1", "0", out);
            remaining = -1;
            if (status == 0) break;
            assert(status == -5 && expected.calls == 0);
            ++failures;
        }
        assert(failures > 0 && expected.calls == 1);
    }
    expected = {"25", nullptr, 0, 255};
    assert(ec_complex_norm_squared("-3", "4", out) == 255 && expected.calls == 1);
    expected.calls = expected.status = 0;
    for (int i = 0; i < 32; ++i) {
        remaining = i;
        const int status = ec_complex_norm_squared("-3", "4", out);
        remaining = -1;
        if (status == 0) break;
        assert(status == -5 && expected.calls == 0);
    }
    assert(expected.calls == 1);
    expected.calls = 0;
    assert(ec_complex_norm_squared("-3", "4", out) == 0 && expected.calls == 1);

    // Retained compound assignments must leave both operands usable
    // after a refused copy. Retry on the very same fixture each time.
    const char *parts[] = {"3", "4", "0", "0", "3", "4"};
    for (int op = 0; op < 2; ++op) {
        ec_benchmark_fixture *f = ec_benchmark_complex_new(op, 6, parts);
        assert(f);
        for (int i = 0; i < 2; ++i) {
            remaining = i;
            assert(ec_benchmark_fixture_run(f, 1) == -2);
            assert(remaining == -1);
            assert(ec_benchmark_fixture_run(f, 2) == 0);
        }
        ec_benchmark_fixture_free(f);
    }
    assert(ec_rational_parts("1/2", {nullptr, check}) == -1);
    assert(ec_rational_parts("1/2", {&expected, nullptr}) == -1);
    assert(ec_polynomial_eval(nullptr, 1, 0, out) == -1);
    assert(ec_bivariate_eval(nullptr, 1, 1, 0, 0, out) == -1);
    const int64_t c = 1;
    const std::size_t oversized = static_cast<std::size_t>(INT_MAX) + 1;
    assert(ec_bivariate_resultant(1, &c, nullptr, 1, 1, 0, out) == -1);
    assert(ec_bivariate_eval(&c, 1, 0, 0, 0, out) == -1);
    assert(ec_bivariate_eval(&c, oversized, 1, 0, 0, out) == -6);
    assert(ec_polynomial_binary_eval(3, &c, 1, &c, oversized, 0, out) == -6);

    int degree = 42;
    const int64_t p[] = {-1, 0, 1}, q[] = {-1, 1, 0, 0, 0}, zero[] = {0, 0};
    assert(ec_polynomial_gcd_degree(p, 3, nullptr, 1, &degree) == -1);
    assert(ec_polynomial_gcd_degree(nullptr, 3, q, 5, &degree) == -1);
    assert(ec_polynomial_gcd_degree(p, 3, q, 0, &degree) == -1);
    assert(ec_polynomial_gcd_degree(p, 3, q, 5, nullptr) == -1);
    assert(ec_polynomial_gcd_degree(p, 3, q, oversized, &degree) == -6);
    assert(ec_polynomial_square_free_degree(nullptr, 1, &degree) == -1);
    assert(ec_polynomial_square_free_degree(p, 0, &degree) == -1);
    assert(ec_polynomial_square_free_degree(p, 3, nullptr) == -1);
    assert(ec_polynomial_square_free_degree(p, oversized, &degree) == -6);
    const int calls = expected.calls;
    assert(ec_polynomial_binary_eval(5, p, 3, q, oversized, 7, out) == -1);
    assert(ec_bivariate_resultant(2, p, q, 1, 1, 7, out) == -1);
    assert(ec_bivariate_resultant(-1, p, q, 1, 1, 7, out) == -1);
    assert(expected.calls == calls);
    remaining = 0;
    assert(ec_polynomial_gcd_degree(p, 3, q, 5, &degree) == -5);
    remaining = 0;
    assert(ec_polynomial_square_free_degree(p, 3, &degree) == -5);
    remaining = -1;
    assert(degree == 42);
    assert(ec_polynomial_gcd_degree(p, 3, q, 5, &degree) == 0 && degree == 1);
    assert(ec_polynomial_square_free_degree(p, 3, &degree) == 0 && degree == 2);
    assert(ec_polynomial_gcd_degree(zero, 2, zero, 2, &degree) == 0 && degree == -1);
    assert(ec_polynomial_square_free_degree(zero, 2, &degree) == 0 && degree == -1);

    // With a zero second operand, no polynomial reduction is needed.
    // Both axes must release the temporary arrays for y - x (CORE R10).
    const int64_t line[] = {0, 1, -1, 0}, empty[] = {0, 0, 0, 0};
    for (int axis = 1; axis >= 0; --axis) {
        Expected value = {"0", nullptr, 0, 0};
        const auto before = live_arrays;
        assert(ec_bivariate_resultant(axis, line, empty, 2, 2, 3, {&value, check}) == 0);
        assert(value.calls == 1);
        assert(live_arrays == before);
    }

    // Reject the first native vector or matrix allocation, then retry.
    const int64_t a[] = {1, 2, 3, 4};
    double result[4] = {};
    double scalar = 0;
    int check = -1;
    remaining = 0;
    assert(ec_vector_dot_projection(4, a, a, &scalar) == -5);
    assert(remaining == -1);
    assert(ec_vector_dot_projection(4, a, a, &scalar) == 0 && scalar == 30);
    remaining = 0;
    assert(ec_vector_norm_projection(4, a, &scalar) == -5 && scalar == 30);
    assert(remaining == -1);
    assert(ec_vector_norm_projection(2, a + 2, &scalar) == 0 && scalar == 5);
    remaining = 0;
    assert(ec_vector_binary_projection(0, 4, a, a, result) == -5 && remaining == -1);
    assert(ec_vector_binary_projection(0, 4, a, a, result) == 0 && result[3] == 8);
    remaining = 0;
    assert(ec_vector_cross3_projection(3, a, a + 1, result) == -5 && remaining == -1);
    assert(ec_vector_cross3_projection(3, a, a + 1, result) == 0);
    assert(result[0] == -1 && result[1] == 2 && result[2] == -1 && result[3] == 8);
    remaining = 0;
    assert(ec_matrix_binary_projection(2, 2, a, a, result) == -5 && remaining == -1);
    assert(ec_matrix_binary_projection(2, 2, a, a, result) == 0);
    assert(result[0] == 7 && result[1] == 10 && result[2] == 15 && result[3] == 22);
    remaining = 0;
    assert(ec_matrix_transpose_projection(2, a, result) == -5 && remaining == -1);
    assert(ec_matrix_transpose_projection(2, a, result) == 0);
    assert(result[0] == 1 && result[1] == 3 && result[2] == 2 && result[3] == 4);
    remaining = 0;
    assert(ec_bareiss_determinant_projection(2, a, &scalar) == -5 && remaining == -1);
    assert(ec_bareiss_determinant_projection(2, a, &scalar) == 0 && scalar == -2);
    scalar = 30;
    remaining = 0;
    assert(ec_bareiss_inverse_projection(2, a, &scalar, result, &check) == -5);
    assert(remaining == -1 && scalar == 30 && check == -1);
    assert(ec_bareiss_inverse_projection(2, a, &scalar, result, &check) == 0 && scalar == -2 && check == 2);
    assert(result[0] == 4 && result[1] == -2 && result[2] == -3 && result[3] == 1);

    // Refused input lifts fail separately from valid negative signs.
    const int64_t triangle[] = {0,0, 13,2, 3,17, 4,4};
    const int64_t tetrahedron[] = {0,0,0, 13,2,1, 3,17,-2, 4,5,19};
    remaining = 0;
    assert(ec_orientation2(6, triangle) == -5 && remaining == -1);
    assert(ec_orientation2(6, triangle) == 1);
    remaining = 0;
    assert(ec_orientation3(12, tetrahedron) == -5 && remaining == -1);
    assert(ec_orientation3(12, tetrahedron) == -1);
    remaining = 0;
    assert(ec_incircle2(8, triangle) == -5 && remaining == -1);
    assert(ec_incircle2(8, triangle) == 1);
    remaining = 0;
    assert(ec_determinant2_projection(6, triangle, &scalar) == -5 && scalar == -2);
    assert(remaining == -1);
    assert(ec_determinant2_projection(6, triangle, &scalar) == 0 && scalar == 215);
    remaining = 0;
    assert(ec_determinant3_projection(12, tetrahedron, &scalar) == -5 && scalar == 215);
    assert(remaining == -1);
    assert(ec_determinant3_projection(12, tetrahedron, &scalar) == 0 && scalar == -4146);

    // Failed point construction must leave both coordinates unchanged.
    const int64_t cross[] = {0, 0, 4, 4, 0, 4, 4, 0};
    remaining = 0;
    assert(ec_line2_intersection_projection(8, cross, result) == -5);
    assert(remaining == -1 && result[0] == 4 && result[1] == -2);
    assert(ec_line2_intersection_projection(8, cross, result) == 0);
    assert(result[0] == 2 && result[1] == 2);

    // A failed metric must leave the caller's sentinel untouched.
    const int64_t singleton[] = {3, 4, 3, 4, 0, 0};
    scalar = 17;
    remaining = 0;
    assert(ec_segment2_point_distance_projection(6, singleton, &scalar) == -5);
    assert(remaining == -1 && scalar == 17);
    assert(ec_segment2_point_distance_projection(6, singleton, &scalar) == 0 && scalar == 5);
    remaining = 0;
    assert(ec_circle2_segment_excess_sign(3, 6, cross) == -5);
    assert(remaining == -1);
    assert(ec_circle2_segment_excess_sign(3, 6, cross) == 1);
    const int64_t plane[] = {0,0,0, 1,0,0, 0,1,0, 0,0,7};
    remaining = 0;
    assert(ec_line3_relation(0, 9, plane) == -5);
    assert(remaining == -1);
    assert(ec_line3_relation(0, 9, plane) == 0);
    remaining = 0;
    assert(ec_plane3_point_distance_projection(12, plane, &scalar) == -5);
    assert(remaining == -1 && scalar == 5);
    assert(ec_plane3_point_distance_projection(12, plane, &scalar) == 0 && scalar == 7);
    remaining = 0;
    assert(ec_triangle3_relation(0, 12, plane) == -5);
    assert(remaining == -1);
    assert(ec_triangle3_relation(0, 12, plane) == 0);
}
