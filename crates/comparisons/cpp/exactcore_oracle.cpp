#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#define CORE_LEVEL 3
#include <CORE/CORE.h>
#include <CORE/ComplexT.h>
#include <CORE/IntervalT.h>
#include <CORE/geometry2d.h>
#include <CORE/geometry3d.h>
#include <CORE/linearAlgebraT.h>
#include <CORE/poly/Curves.h>
#include <CORE/poly/Descartes.h>
#include <CORE/poly/Poly.h>
#include <CORE/poly/Sturm.h>

#undef double
#undef long

#include "complex_inputs.h"
#include "empty_circle_complex.h"
#include "exactcore_oracle.h"
#include "linear_inputs.h"
#include "line2_inputs.h"
#include "rational_inputs.h"
#include "real_inputs.h"
#include "triangle_query.h"

namespace {

// CORE's decimal get_str uses signed int for the GMP buffer length.
// Check its bounds before narrowing. Stream insertion can swallow a
// bad_alloc and return a valid-looking prefix of the intended integer.
std::string render(const CORE::BigInt &value) {
    if (mpz_sizeinbase(value.mp(), 10) > std::numeric_limits<int>::max() - 2u)
        throw std::length_error("integer text");
    return value.get_str();
}

std::string render(const CORE::BigRat &value) {
    const std::size_t limit = std::numeric_limits<int>::max() - 3u;
    const std::size_t num = mpz_sizeinbase(mpq_numref(value.mp()), 10);
    if (num > limit || mpz_sizeinbase(mpq_denref(value.mp()), 10) > limit - num)
        throw std::length_error("fraction text");
    return value.get_str();
}

int publish(OracleTextReceiver out, const std::string &first,
            const std::string &second = {}) {
    return out.receive(out.context, first.data(), first.size(),
                       second.empty() ? nullptr : second.data(), second.size());
}

template <typename Query>
int text_query(OracleTextReceiver out, Query query) {
    if (!out.context || !out.receive) return -1;
    try {
        return query();
    } catch (const std::bad_alloc &) {
        return -5;
    } catch (const std::length_error &) {
        return -6;
    } catch (...) {
        return -4;
    }
}

using comparison_input::rational;

CORE::Expr expression(const char *text) {
    return CORE::Expr(rational(text));
}

CORE::Expr integer_expression(std::int64_t value) {
    return CORE::Expr(CORE::BigInt(std::to_string(value)));
}

::Point2d point2(const std::int64_t *coordinates) {
    return ::Point2d(integer_expression(coordinates[0]), integer_expression(coordinates[1]));
}

::Point3d point3(const std::int64_t *coordinates) {
    return ::Point3d(
        integer_expression(coordinates[0]),
        integer_expression(coordinates[1]),
        integer_expression(coordinates[2]));
}

// Reject impossible spans before reading even the last coefficient.
// The caller still owns the declared readable range.
int coefficient_status(const std::int64_t *data, std::size_t count) {
    if (!data || !count) return -1;
    if (count > std::numeric_limits<int>::max() ||
        count > std::numeric_limits<std::ptrdiff_t>::max() / sizeof(*data)) return -6;
    return 0;
}

// CORE pseudo-division compares the original storage degree with the
// reduced dividend. With padding, gcd and res can recurse without progress.
std::size_t significant_count(
    const std::int64_t *data, std::size_t count, std::size_t stride = 1) {
    while (count && data[(count - 1) * stride] == 0) --count;
    return count;
}

// Only use after validating the span and removing high zero coefficients.
CORE::Polynomial<CORE::BigInt> polynomial(
    const std::int64_t *data, std::size_t count, std::size_t stride = 1) {
    if (!count) return {};
    std::vector<CORE::BigInt> converted(count);
    for (std::size_t i = 0; i < count; ++i) {
        converted[i] = CORE::BigInt(std::to_string(data[i * stride]));
    }
    return CORE::Polynomial<CORE::BigInt>(static_cast<int>(count - 1), converted.data());
}

// res computes m*n in signed int for parity. Successive remainders
// decrease one degree. Composition also needs room for the constant term.
bool degree_product_fits(std::size_t left, std::size_t right) {
    return left <= 1 || right <= 1 ||
           left - 1 <= (std::numeric_limits<int>::max() - 1u) / (right - 1);
}

enum class RowAxis { X, Y };

CORE::BiPoly<CORE::BigInt> bivariate(
    const std::int64_t *coefficients,
    std::size_t x_count,
    std::size_t y_count,
    RowAxis axis) {
    const std::size_t limit = std::numeric_limits<int>::max();
    if (x_count > limit || y_count > limit ||
        x_count > std::numeric_limits<std::ptrdiff_t>::max() / sizeof(*coefficients) / y_count)
        throw std::length_error("coefficient grid");
    // CORE indexes rows by the eliminated power. Build that order directly
    // to avoid convertXpoly's leaked degree array (R10). A zero row must
    // keep its position but own no coefficients before contract() (R11).
    const bool by_y = axis == RowAxis::Y;
    const std::size_t height = by_y ? y_count : x_count;
    const std::size_t width = by_y ? x_count : y_count;
    const std::size_t stride = by_y ? y_count : 1;
    std::vector<CORE::Polynomial<CORE::BigInt> > rows;
    rows.reserve(height);
    for (std::size_t i = 0; i < height; ++i) {
        const auto *row = coefficients + (by_y ? i : i * y_count);
        rows.push_back(polynomial(row, significant_count(row, width, stride), stride));
    }
    return CORE::BiPoly<CORE::BigInt>(rows);
}

template <typename T>
double numeric(const T &value) {
    return value.doubleValue();
}

double numeric(const CORE::Expr &value) {
    return value.doubleValue();
}

double numeric(const CORE::BigRat &value) {
    return value.doubleValue();
}

double numeric(const CORE::BigInt &value) {
    return value.doubleValue();
}

template <typename Query>
int checked_query(Query query) {
    try {
        return query();
    } catch (const std::bad_alloc &) {
        return -5;
    } catch (...) {
        return -4;
    }
}

int project(double value, double *out) {
    if (!std::isfinite(value)) return -7;
    *out = value;
    return 0;
}

}  // namespace

extern "C" int ec_rational_binary(
    int operation,
    const char *left,
    const char *right,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (operation < 0 || operation > 3) return -1;
        const CORE::BigRat a = rational(left);
        const CORE::BigRat b = rational(right);
        if (operation == 3 && b == 0) return -3;
        auto result = comparison_input::binary(operation, a, b);
        result.canonicalize();
        return publish(out, render(result));
    });
}

extern "C" int ec_rational_unary(
    int operation,
    const char *text,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (operation < 0 || operation > 2) return -1;
        const CORE::BigRat value = rational(text);
        if (operation == 2 && value == 0) return -3;
        auto result = comparison_input::unary(operation, value);
        result.canonicalize();
        return publish(out, render(result));
    });
}

extern "C" int ec_rational_compare(const char *left, const char *right) {
    try {
        const CORE::BigRat a = rational(left);
        const CORE::BigRat b = rational(right);
        return comparison_input::order(a, b);
    } catch (const std::bad_alloc &) {
        return -5;
    } catch (...) {
        return -2;
    }
}

extern "C" int ec_rational_parts(
    const char *text,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        const CORE::BigRat value = rational(text);
        const std::string numerator = render(value.numerator());
        return publish(out, numerator, render(value.denominator()));
    });
}

enum class UnaryStatus { Invalid, ExactZero, Expression };

// CORE can assert a conditional zero at its escape or cutoff bound. Prove
// zeros on rational inputs before construction, which also avoids the pinned
// library's acos(1) construction stall. Nonzero multiples of pi and odd
// multiples of pi/2 are irrational.
static UnaryStatus unary_expression(int operation, const char *text, std::uint32_t root_degree,
                                    CORE::Expr &result) {
    if (operation == 4 && root_degree == 0) return UnaryStatus::Invalid;
    const CORE::BigRat input = rational(text);
    // CORE exits on domain errors, bypassing the adapter's exception handler.
    switch (operation) {
        case 2: case 4: // square and even-degree roots
            if ((operation == 2 || root_degree % 2 == 0) && input < 0)
                return UnaryStatus::Invalid;
            break;
        case 6: case 7: case 8: // logarithms
            if (input <= 0) return UnaryStatus::Invalid;
            break;
        case 12: case 13: // asin and acos
            if (input < -1 || input > 1) return UnaryStatus::Invalid;
            break;
        case 18: // zero is the only rational multiple of pi
            if (input == 0) return UnaryStatus::Invalid;
            break;
    }
    switch (operation) {
        case 0: case 1: case 2: case 3: case 4: case 15: // algebraic
        case 9: case 11: case 12: case 14: // sin, tan, asin, atan
            if (input == 0) return UnaryStatus::ExactZero;
            break;
        case 6: case 7: case 8: case 13: // logarithms and acos
            if (input == 1) return UnaryStatus::ExactZero;
            break;
    }
    if (operation == 13 && (input.cmp(1, 2) > 0 || input.cmp(-1, 2) < 0)) {
        // CORE's outer acos branch recurses without reducing the argument.
        // Reduce in BigRat so even 1 - |x| below binary64 survives. The
        // principal half-angle lies in [0, pi/6) and asin gets an input < 1/2.
        const bool negative = input < 0;
        const CORE::BigRat half = (CORE::BigRat(1) - (negative ? -input : input)) / 2;
        const CORE::Expr angle = 2 * asin(sqrt(CORE::Expr(half)));
        result = negative ? CORE::pi() - angle : angle;
    } else {
        result = real_input::unary(operation, CORE::Expr(input), root_degree);
    }
    return UnaryStatus::Expression;
}

extern "C" int ec_expr_unary_projection(int operation, const char *text,
                                        std::uint32_t degree, double *out) {
    if (!out || operation < 0 || operation > 18) return -1;
    return checked_query([&]() -> int {
        CORE::Expr result;
        const UnaryStatus status = unary_expression(operation, text, degree, result);
        if (status == UnaryStatus::Invalid) return -2;
        return project(status == UnaryStatus::ExactZero ? 0.0 : result.doubleValue(), out);
    });
}

extern "C" int ec_expr_binary_projection(int operation, const char *left,
                                         const char *right, double *out) {
    if (!out || operation < 0 || operation > 3) return -1;
    return checked_query([&]() -> int {
        const CORE::BigRat a = rational(left);
        const CORE::BigRat b = rational(right);
        if (operation == 3 && b == 0) return -2;
        return project(real_input::binary(operation, CORE::Expr(a), CORE::Expr(b)).doubleValue(), out);
    });
}

extern "C" int ec_expr_power_projection(const char *text, std::int64_t exponent, double *out) {
    if (!out) return -1;
    // CORE negates a negative exponent in signed long arithmetic.
    if (exponent <= std::numeric_limits<long>::min() ||
        exponent > std::numeric_limits<long>::max()) return -2;
    return checked_query([&]() -> int {
        const CORE::BigRat base = rational(text);
        if (base == 0 && exponent < 0) return -2;
        return project(pow(CORE::Expr(base), static_cast<long>(exponent)).doubleValue(), out);
    });
}

extern "C" int ec_expr_constant_projection(int operation, double *out) {
    if (!out || operation < 0 || operation > 1) return -1;
    return checked_query([&]() { return project(real_input::constant(operation).doubleValue(), out); });
}

extern "C" int ec_expr_sign_unary(int operation, const char *text, std::uint32_t degree) {
    if (operation < 0 || operation > 18) return -2;
    return checked_query([&]() -> int {
        CORE::Expr result;
        const UnaryStatus status = unary_expression(operation, text, degree, result);
        if (status == UnaryStatus::Invalid) return -2;
        if (status == UnaryStatus::ExactZero) return 0;
        const int sign = CORE::sign(result);
        return sign == 0 ? -3 : sign;
    });
}

extern "C" int ec_expr_round(int operation, const char *text, OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (operation < 0 || operation > 1) return -1;
        const CORE::Expr value = expression(text);
        const CORE::BigInt result = operation == 0 ? CORE::floor(value) : CORE::ceil(value);
        return publish(out, render(result));
    });
}

extern "C" int ec_complex_binary(
    int operation,
    const char *ar,
    const char *ai,
    const char *br,
    const char *bi,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (operation < 0 || operation > 3) return -1;
        const comparison_input::Cartesian a(rational(ar), rational(ai));
        const comparison_input::Cartesian b(rational(br), rational(bi));
        if (operation == 3 && b == CORE::BigRat(0)) return -3;
        const auto result = comparison_input::combine(operation, a, b);
        const std::string real = render(result.re());
        return publish(out, real, render(result.im()));
    });
}

extern "C" int ec_complex_norm_squared(
    const char *real,
    const char *imag,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        const comparison_input::Cartesian z(rational(real), rational(imag));
        return publish(out, render(comparison_input::norm_squared(z)));
    });
}

namespace {

// MatrixT allocates dim1 * dim2 entries using signed int arithmetic.
// bareissInverse builds a second square with twice the input order.
bool square_fits(std::size_t order, bool augmented = false) {
    const std::size_t limit = std::numeric_limits<int>::max() / (augmented ? 4 : 1);
    return !order || order <= limit / order;
}

int project(const VectorT<CORE::BigRat> &vector, double *out) {
    for (int i = 0; i < vector.dimension(); ++i) {
        const int status = project(numeric(vector[i]), out + i);
        if (status) return status;
    }
    return 0;
}

int project(const MatrixT<CORE::BigRat> &matrix, double *out) {
    const int n = matrix.dimension_1();
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            const int status = project(numeric(matrix(i, j)), out + i * n + j);
            if (status) return status;
        }
    }
    return 0;
}

// The intersection of integer supports has denominator dividing the
// absolute direction determinant. Each difference is smaller than 2^64,
// so that determinant is smaller than 2^129. An enclosing interval
// strictly inside (-2^-129, 2^-129) therefore proves exact zero.
int project_line_coordinate(CORE::Expr value, double *out) {
    const auto &initial = value.r_approx(52);
    if (!initial.has_zero() || initial.is_exact()) return project(initial.get_d(), out);

    // A relative approximation spanning zero can have a nonzero center.
    // Request 129 separation bits plus more than a binary64 significand.
    const auto &refined = value.a_approx(192);
    if (!refined.has_zero()) return project(refined.get_d(), out);
    const double separation = std::ldexp(1.0, -129);
    if (refined.getLeft().get_d(MPFR_RNDD) > -separation &&
        refined.getRight().get_d(MPFR_RNDU) < separation)
        return project(0.0, out);
    return -8;
}

} // namespace

extern "C" int ec_vector_dot_projection(
    std::size_t count, const std::int64_t *left, const std::int64_t *right, double *out) {
    if (!out || (count && (!left || !right))) return -1;
    if (!count) return project(0, out);
    if (count > std::numeric_limits<int>::max()) return -6;
    return checked_query([&]() -> int {
        const int n = static_cast<int>(count);
        const auto a = comparison_linear::vector(left, n);
        const auto b = comparison_linear::vector(right, n);
        return project(comparison_linear::dot_projection(a, b), out);
    });
}

extern "C" int ec_vector_binary_projection(
    int operation, std::size_t count, const std::int64_t *left,
    const std::int64_t *right, double *out) {
    if (operation != 0 && operation != 1) return -1;
    if (!count) return 0;
    if (!left || !right || !out) return -1;
    if (count > std::numeric_limits<int>::max()) return -6;
    return checked_query([&]() -> int {
        const int n = static_cast<int>(count);
        const auto a = comparison_linear::vector(left, n);
        const auto b = comparison_linear::vector(right, n);
        const auto result = operation == 0 ? a + b : a - b;
        return project(result, out);
    });
}

extern "C" int ec_vector_cross3_projection(
    std::size_t count, const std::int64_t *left, const std::int64_t *right, double *out) {
    if (count != 3 || !left || !right || !out) return -1;
    return checked_query([&]() -> int {
        const auto a = comparison_linear::vector(left, 3);
        const auto b = comparison_linear::vector(right, 3);
        const auto result = a.cross(b);
        return project(result, out);
    });
}

extern "C" int ec_vector_norm_projection(
    std::size_t count, const std::int64_t *values, double *out) {
    if (!out || (count && !values)) return -1;
    if (count > std::numeric_limits<std::uint32_t>::max()) return -6;
    if (!count) return project(0, out);
    return checked_query([&]() -> int {
        return project(comparison_linear::norm_projection(count, [values](std::size_t i) {
            return comparison_linear::component(values[i]);
        }), out);
    });
}

extern "C" int ec_matrix_binary_projection(
    int operation, std::size_t order, const std::int64_t *left,
    const std::int64_t *right, double *out) {
    if (operation < 0 || operation > 2) return -1;
    if (!order) return 0;
    if (!left || !right || !out) return -1;
    if (!square_fits(order)) return -6;
    return checked_query([&]() -> int {
        const int n = static_cast<int>(order);
        const auto a = comparison_linear::matrix(left, n);
        const auto b = comparison_linear::matrix(right, n);
        if (operation == 0) return project(a + b, out);
        if (operation == 1) return project(a - b, out);
        return project(a * b, out);
    });
}

extern "C" int ec_matrix_transpose_projection(
    std::size_t order, const std::int64_t *values, double *out) {
    if (!order) return 0;
    if (!values || !out) return -1;
    if (!square_fits(order)) return -6;
    return checked_query([&]() -> int {
        return project(transpose(comparison_linear::matrix(values, static_cast<int>(order))), out);
    });
}

extern "C" int ec_bareiss_determinant_projection(
    std::size_t order, const std::int64_t *values, double *out) {
    if (!out || (order && !values)) return -1;
    if (!order) return project(1, out);
    if (!square_fits(order)) return -6;
    return checked_query([&]() -> int {
        const auto matrix = comparison_linear::matrix(values, static_cast<int>(order));
        return project(numeric(matrix.determinant()), out);
    });
}

extern "C" int ec_bareiss_inverse_projection(
    std::size_t order, const std::int64_t *values, double *reported_determinant,
    double *block, int *inverse_check) {
    if (!reported_determinant || !inverse_check || (order && (!values || !block))) return -1;
    if (!order) {
        *inverse_check = static_cast<int>(comparison_linear::InverseCheck::verified);
        return project(1, reported_determinant);
    }
    if (!square_fits(order, true)) return -6;
    return checked_query([&]() -> int {
        const int n = static_cast<int>(order);
        const auto matrix = comparison_linear::matrix(values, n);
        MatrixT<CORE::BigRat> output(n);
        const auto divisor = matrix.bareissInverse(&output);
        const double reported = numeric(divisor);
        if (!std::isfinite(reported)) return -7;
        const int status = project(output, block);
        if (status) return status;
        // Preserve the diagnostic projection before consuming the exact block.
        *inverse_check = static_cast<int>(
            comparison_linear::normalize_and_check(matrix, divisor, output));
        *reported_determinant = reported;
        return 0;
    });
}

extern "C" int ec_orientation2(std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || count != 6) return -2;
    return checked_query([&]() -> int {
        return ::orientation2d(point2(coordinates), point2(coordinates + 2), point2(coordinates + 4));
    });
}

extern "C" int ec_determinant2_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 6 || !out) return -2;
    return checked_query([&]() -> int {
        const auto value = ::area(point2(coordinates), point2(coordinates + 2), point2(coordinates + 4));
        return project(numeric(value), out);
    });
}

extern "C" int ec_between2(std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || count != 6) return -2;
    return checked_query([&]() -> int {
        return ::between(point2(coordinates), point2(coordinates + 2), point2(coordinates + 4));
    });
}

extern "C" int ec_line2_relation(int operation, std::size_t count,
                                  const std::int64_t *coordinates) {
    if (!coordinates || !count || count != comparison_lines::line_count(operation)) return -2;
    if (!comparison_lines::directions(coordinates, count)) return -3;
    return checked_query([&]() -> int {
        const ::Line2d first(point2(coordinates), point2(coordinates + 2));
        if (operation == 5) return first.isVertical();
        if (operation == 6) return first.isHorizontal();
        const ::Point2d third = point2(coordinates + 4);
        if (operation == 0) return first.orientation(third);
        if (operation == 1) return first.contains(third);
        const ::Line2d second(third, point2(coordinates + 6));
        switch (operation) {
            case 2: return first.isParallel(second);
            case 3: return first.intersects(second);
            case 4: return first.isCoincident(second);
            default: return -2;
        }
    });
}

extern "C" int ec_line2_intersection_projection(std::size_t count,
                                                 const std::int64_t *coordinates,
                                                 double *output) {
    if (!coordinates || !output || count != 8) return -2;
    if (!comparison_lines::directions(coordinates, count)) return -3;
    return checked_query([&]() -> int {
        const ::Line2d first(point2(coordinates), point2(coordinates + 2));
        const ::Line2d second(point2(coordinates + 4), point2(coordinates + 6));
        std::unique_ptr<::GeomObj> object(first.intersection(second));
        if (!object) return 1;
        if (dynamic_cast<const ::Line2d *>(object.get())) return 2;
        const auto *point = dynamic_cast<const ::Point2d *>(object.get());
        if (!point) return -4;
        double x, y;
        int status = project_line_coordinate(point->X(), &x);
        if (status) return status;
        status = project_line_coordinate(point->Y(), &y);
        if (status) return status;
        output[0] = x;
        output[1] = y;
        return 0;
    });
}

extern "C" int ec_segment2_relation(int operation, std::size_t count,
                                     const std::int64_t *coordinates) {
    if (!coordinates || !count || count != comparison_lines::segment_count(operation)) return -2;
    if (operation == 3 && !comparison_lines::directions(coordinates, count)) return -3;
    return checked_query([&]() -> int {
        ::Segment2d first(point2(coordinates), point2(coordinates + 2));
        const ::Point2d third = point2(coordinates + 4);
        if (operation == 0) return first.contains(third);
        const ::Segment2d second(third, point2(coordinates + 6));
        switch (operation) {
            case 1: return first.intersects(second);
            case 2: return first.isCoincident(second);
            case 3: return first.isParallel(second);
            default: return -2;
        }
    });
}

extern "C" int ec_incircle2(std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || count != 8) return -2;
    return checked_query([&]() -> int {
        const ::Point2d a = point2(coordinates);
        const ::Point2d b = point2(coordinates + 2);
        const ::Point2d c = point2(coordinates + 4);
        // The pinned constructor exits the process on zero orientation.
        if (::orientation2d(a, b, c) == 0) return -3;
        return ::Circle2d(a, b, c).side_of(point2(coordinates + 6));
    });
}

namespace {

// A relative enclosure can have a badly rounded midpoint after
// cancellation, especially when two large radii are subtracted.
// Accept only a shared nearest-even result. Try absolute refinement
// once before refusing to publish an ambiguous projection.
int project_metric(CORE::Expr value, double *out) {
    const auto rounded = [&](const CORE::BigFloat2 &bounds) {
        const double low = bounds.getLeft().get_d(MPFR_RNDN);
        const double high = bounds.getRight().get_d(MPFR_RNDN);
        if (low != high) return -8;
        return project(low, out);
    };
    const int status = rounded(value.r_approx(64));
    if (status != -8) return status;
    if (CORE::sign(value) == 0) return project(0.0, out);
    return rounded(value.a_approx(256));
}

// CORE projects even a singleton onto its undefined supporting line.
// For equal endpoints use the sole point, preserving exact Expr arithmetic.
CORE::Expr closed_segment_distance(const std::int64_t *ends, const ::Point2d &query) {
    const auto start = point2(ends);
    if (!comparison_lines::proper(ends)) return start.distance(query);
    return ::Segment2d(start, point2(ends + 2)).distance(query);
}

} // namespace

extern "C" int ec_disk2_line_gap_sign(
    std::int64_t radius, std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || count != 6) return -2;
    if (radius < 0 || !comparison_lines::proper(coordinates + 2)) return -3;
    return checked_query([&]() -> int {
        ::Circle2d circle(point2(coordinates), integer_expression(radius));
        return CORE::sign(circle.distance(::Line2d(point2(coordinates + 2), point2(coordinates + 4))));
    });
}

extern "C" int ec_circle2_segment_excess_sign(
    std::int64_t radius, std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || count != 6) return -2;
    if (radius < 0) return -3;
    return checked_query([&]() -> int {
        const auto distance = closed_segment_distance(coordinates + 2, point2(coordinates));
        return CORE::sign(distance - integer_expression(radius));
    });
}

extern "C" int ec_circle2_point_excess_projection(
    std::int64_t radius, std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 4 || !out) return -2;
    if (radius < 0) return -3;
    return checked_query([&]() -> int {
        ::Circle2d circle(point2(coordinates), integer_expression(radius));
        return project_metric(circle.distance(point2(coordinates + 2)), out);
    });
}

extern "C" int ec_disk2_gap_projection(
    std::int64_t first_radius, std::int64_t second_radius,
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 4 || !out) return -2;
    if (first_radius < 0 || second_radius < 0) return -3;
    return checked_query([&]() -> int {
        ::Circle2d first(point2(coordinates), integer_expression(first_radius));
        ::Circle2d second(point2(coordinates + 2), integer_expression(second_radius));
        return project_metric(first.distance(second), out);
    });
}

extern "C" int ec_point2_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 4 || !out) return -2;
    return checked_query([&]() -> int {
        return project_metric(point2(coordinates).distance(point2(coordinates + 2)), out);
    });
}

extern "C" int ec_line2_point_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 6 || !out) return -2;
    if (!comparison_lines::proper(coordinates)) return -3;
    return checked_query([&]() -> int {
        const ::Line2d line(point2(coordinates), point2(coordinates + 2));
        return project_metric(line.distance(point2(coordinates + 4)), out);
    });
}

extern "C" int ec_segment2_point_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 6 || !out) return -2;
    return checked_query([&]() -> int {
        return project_metric(closed_segment_distance(coordinates, point2(coordinates + 4)), out);
    });
}

extern "C" int ec_orientation3(std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || count != 12) return -2;
    return checked_query([&]() -> int {
        return ::orientation3d(
            point3(coordinates), point3(coordinates + 3), point3(coordinates + 6), point3(coordinates + 9));
    });
}

extern "C" int ec_determinant3_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 12 || !out) return -2;
    return checked_query([&]() -> int {
        // The friend signed_volume gives the signed determinant directly.
        const auto value = signed_volume(point3(coordinates), point3(coordinates + 3),
                                         point3(coordinates + 6), point3(coordinates + 9));
        return project(numeric(value), out);
    });
}

extern "C" int ec_line3_relation(int operation, std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || !count || count != comparison_spatial::line_count(operation)) return -2;
    if (!comparison_spatial::lines(operation, coordinates)) return -3;
    return checked_query([&]() -> int {
        const ::Line3d first(point3(coordinates), point3(coordinates + 3));
        const ::Point3d third = point3(coordinates + 6);
        if (operation == 0) return first.contains(third) ? 1 : 0;
        const ::Line3d second(third, point3(coordinates + 9));
        switch (operation) {
            case 1: return first.isParallel(second) ? 1 : 0;
            case 2: return first.isSkew(second) ? 1 : 0;
            case 3: return first.intersects(second);
            case 4: return first.isCoincident(second) ? 1 : 0;
            default: return -2;
        }
    });
}

extern "C" int ec_segment3_relation(int operation, std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || !count || count != comparison_spatial::segment_count(operation)) return -2;
    return checked_query([&]() -> int {
        const ::Segment3d first(point3(coordinates), point3(coordinates + 3));
        const ::Point3d third = point3(coordinates + 6);
        if (operation == 0) return first.contains(third) ? 1 : 0;
        const ::Segment3d second(third, point3(coordinates + 9));
        switch (operation) {
            case 1: return first.intersects(second);
            case 2: return first.isCoincident(second) ? 1 : 0;
            case 3: return first.isCoplanar(second) ? 1 : 0;
            default: return -2;
        }
    });
}

extern "C" int ec_plane3_relation(int operation, std::size_t count, const std::int64_t *coordinates) {
    if (!coordinates || !count || count != comparison_spatial::plane_count(operation)) return -2;
    if ((operation == 2 || operation == 3) && !comparison_spatial::direction(coordinates + 9)) return -3;
    return checked_query([&]() -> int {
        const ::Plane3d first(point3(coordinates), point3(coordinates + 3), point3(coordinates + 6));
        if (first.normal().isZero()) return -3;
        const ::Point3d fourth = point3(coordinates + 9);
        if (operation == 0) return first.contains(fourth) ? 1 : 0;
        if (operation == 1) {
            const CORE::Expr value = first.apply(fourth);
            return CORE::sign(value);
        }
        const ::Point3d fifth = point3(coordinates + 12);
        if (operation == 2) return first.contains(::Line3d(fourth, fifth)) ? 1 : 0;
        if (operation == 3) return first.intersects(::Line3d(fourth, fifth));
        if (operation == 4) return first.contains(::Segment3d(fourth, fifth)) ? 1 : 0;
        if (operation == 5) return first.intersects(::Segment3d(fourth, fifth));
        const ::Plane3d second(fourth, fifth, point3(coordinates + 15));
        if (second.normal().isZero()) return -3;
        if (operation == 6) return first.isParallel(second) ? 1 : 0;
        if (operation == 7) return first.intersects(second);
        return -2;
    });
}

extern "C" int ec_point3_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 6 || !out) return -2;
    return checked_query([&]() -> int {
        return project_metric(point3(coordinates).distance(point3(coordinates + 3)), out);
    });
}

extern "C" int ec_line3_point_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 9 || !out) return -2;
    if (!comparison_spatial::direction(coordinates)) return -3;
    return checked_query([&]() -> int {
        const ::Line3d line(point3(coordinates), point3(coordinates + 3));
        return project_metric(line.distance(point3(coordinates + 6)), out);
    });
}

extern "C" int ec_segment3_point_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 9 || !out) return -2;
    return checked_query([&]() -> int {
        const auto start = point3(coordinates);
        const auto query = point3(coordinates + 6);
        // A collapsed native segment would project onto a zero direction.
        if (!comparison_spatial::direction(coordinates))
            return project_metric(start.distance(query), out);
        return project_metric(::Segment3d(start, point3(coordinates + 3)).distance(query), out);
    });
}

extern "C" int ec_plane3_point_distance_projection(
    std::size_t count, const std::int64_t *coordinates, double *out) {
    if (!coordinates || count != 12 || !out) return -2;
    return checked_query([&]() -> int {
        const ::Plane3d plane(point3(coordinates), point3(coordinates + 3), point3(coordinates + 6));
        if (plane.normal().isZero()) return -3;
        return project_metric(plane.distance(point3(coordinates + 9)), out);
    });
}

namespace {
struct RunTriangle {
    template <typename Predicate>
    int operator()(const Predicate &predicate) const {
        return predicate() ? 1 : 0;
    }
};
} // namespace

extern "C" int ec_triangle3_relation(int operation, std::size_t count,
                                      const std::int64_t *coordinates) {
    return checked_query([&]() {
        return comparison_spatial::triangle_query(
            operation, count, coordinates, point3, RunTriangle{});
    });
}

extern "C" int ec_polynomial_eval(
    const std::int64_t *coefficients,
    std::size_t coefficient_count,
    std::int64_t x,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (int status = coefficient_status(coefficients, coefficient_count)) return status;
        coefficient_count = significant_count(coefficients, coefficient_count);
        const CORE::Polynomial<CORE::BigInt> value =
            polynomial(coefficients, coefficient_count);
        return publish(out, render(value.eval(CORE::BigInt(std::to_string(x)))));
    });
}

extern "C" int ec_polynomial_binary_eval(
    int operation,
    const std::int64_t *left,
    std::size_t left_count,
    const std::int64_t *right,
    std::size_t right_count,
    std::int64_t x,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (operation < 0 || operation > 4) return -1;
        if (int status = coefficient_status(left, left_count)) return status;
        if (int status = coefficient_status(right, right_count)) return status;
        left_count = significant_count(left, left_count);
        right_count = significant_count(right, right_count);
        if (operation == 3 && !right_count) return -3;
        // Multiplication allocates degree + 1 entries. reduceStep stores
        // the quotient monomial one power higher to make room for scale.
        const std::size_t limit = std::numeric_limits<int>::max();
        if (operation == 2 && left_count && right_count && left_count - 1 > limit - right_count)
            return -6;
        if (operation == 3 && right_count == 1 && left_count == limit) return -6;
        if (operation == 4 && !degree_product_fits(left_count, right_count)) return -6;
        CORE::Polynomial<CORE::BigInt> a = polynomial(left, left_count);
        const CORE::Polynomial<CORE::BigInt> b = polynomial(right, right_count);
        CORE::Polynomial<CORE::BigInt> result;
        switch (operation) {
            case 0: result = a + b; break;
            case 1: result = a - b; break;
            case 2: result = a * b; break;
            case 3:
                a.pseudoRemainder(b);
                result = a;
                break;
            case 4: result = composeHorner(a, b); break;
            default: return -1;
        }
        return publish(out, render(result.eval(CORE::BigInt(std::to_string(x)))));
    });
}

extern "C" int ec_polynomial_derivative_eval(
    const std::int64_t *coefficients,
    std::size_t coefficient_count,
    std::uint32_t order,
    std::int64_t x,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (int status = coefficient_status(coefficients, coefficient_count)) return status;
        coefficient_count = significant_count(coefficients, coefficient_count);
        // Exhaustion follows the true degree, even on a padded constant.
        if (order >= coefficient_count) return publish(out, "0");
        auto value = polynomial(coefficients, coefficient_count);
        for (std::uint32_t index = 0; index < order; ++index) value.differentiate();
        return publish(out, render(value.eval(CORE::BigInt(std::to_string(x)))));
    });
}

extern "C" int ec_polynomial_resultant(
    const std::int64_t *left,
    std::size_t left_count,
    const std::int64_t *right,
    std::size_t right_count,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (int status = coefficient_status(left, left_count)) return status;
        if (int status = coefficient_status(right, right_count)) return status;
        left_count = significant_count(left, left_count);
        right_count = significant_count(right, right_count);
        if (!degree_product_fits(left_count, right_count)) return -6;
        return publish(out, render(CORE::res(
            polynomial(left, left_count),
            polynomial(right, right_count))));
    });
}

extern "C" int ec_polynomial_discriminant(
    const std::int64_t *coefficients,
    std::size_t coefficient_count,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (int status = coefficient_status(coefficients, coefficient_count)) return status;
        coefficient_count = significant_count(coefficients, coefficient_count);
        if (coefficient_count && !degree_product_fits(coefficient_count, coefficient_count - 1))
            return -6;
        return publish(out, render(CORE::disc(polynomial(coefficients, coefficient_count))));
    });
}

extern "C" int ec_polynomial_gcd_degree(
    const std::int64_t *left, std::size_t left_count,
    const std::int64_t *right, std::size_t right_count, int *degree) {
    if (!degree) return -1;
    if (int status = coefficient_status(left, left_count)) return status;
    if (int status = coefficient_status(right, right_count)) return status;
    left_count = significant_count(left, left_count);
    right_count = significant_count(right, right_count);
    // A constant divisor can require a quotient with one extra scale slot.
    if (std::min(left_count, right_count) == 1 &&
        std::max(left_count, right_count) == std::numeric_limits<int>::max()) return -6;
    return checked_query([&]() {
        const auto a = polynomial(left, left_count);
        const auto b = polynomial(right, right_count);
        *degree = CORE::gcd(a, b).getTrueDegree();
        return 0;
    });
}

extern "C" int ec_polynomial_square_free_degree(
    const std::int64_t *coefficients, std::size_t coefficient_count, int *degree) {
    if (!degree) return -1;
    if (int status = coefficient_status(coefficients, coefficient_count)) return status;
    coefficient_count = significant_count(coefficients, coefficient_count);
    return checked_query([&]() {
        auto value = polynomial(coefficients, coefficient_count);
        // The mutated polynomial holds the square-free part. The return
        // value purports to be a GCD and is wrong for a linear input.
        value.sqFreePart();
        *degree = value.getTrueDegree();
        return 0;
    });
}

namespace {

// CORE leaves seq uninitialized for true degree -1, but its destructor
// deletes seq whenever len != 0. Resolve constants before construction.
// A finite Sturm count is at most the degree, strictly below INT_MAX.
template <typename Query>
int sturm_query(const std::int64_t *coefficients, std::size_t count,
                int zero_result, Query query) {
    if (int status = coefficient_status(coefficients, count)) return status;
    count = significant_count(coefficients, count);
    if (count == 0) return zero_result;
    if (count == 1) return 0;
    try {
        const CORE::Sturm<CORE::BigInt> roots(
            polynomial(coefficients, count));
        return query(roots, count - 1);
    } catch (const std::bad_alloc &) {
        return -5;
    } catch (...) {
        return -4;
    }
}

int checked_root_count(int result, std::size_t degree) {
    return result < 0 || static_cast<std::size_t>(result) > degree ? -2 : result;
}

} // namespace

extern "C" int ec_polynomial_root_count(
    const std::int64_t *coefficients,
    std::size_t coefficient_count) {
    return sturm_query(coefficients, coefficient_count, -7,
        [](const CORE::Sturm<CORE::BigInt> &roots, std::size_t degree) {
            return checked_root_count(roots.numberOfRoots(), degree);
        });
}

extern "C" int ec_polynomial_root_count_interval(
    const std::int64_t *coefficients,
    std::size_t coefficient_count,
    std::int64_t lower,
    std::int64_t upper) {
    if (lower > upper) return -1;
    return sturm_query(coefficients, coefficient_count, lower == upper ? 1 : -7,
        [=](const CORE::Sturm<CORE::BigInt> &roots, std::size_t degree) {
            // BigFloat(long) uses sizeof(int)*8 bits even on LP64. The
            // BigInt constructor sizes the mantissa to the actual value.
            const CORE::BigFloat lo(CORE::BigInt(std::to_string(lower)));
            const CORE::BigFloat hi(CORE::BigInt(std::to_string(upper)));
            return checked_root_count(roots.numberOfRoots(lo, hi), degree);
        });
}

extern "C" int ec_polynomial_root_interval_projections(
    const std::int64_t *coefficients,
    std::size_t coefficient_count,
    int (*reserve)(void *, std::size_t, double (**)[2]),
    void *context) {
    if (!reserve || !context) return -1;
    return sturm_query(coefficients, coefficient_count, -7,
        [=](const CORE::Sturm<CORE::BigInt> &roots, std::size_t degree) {
            CORE::BFVecInterval intervals;
            roots.isolateRoots(intervals);
            if (intervals.empty()) return 0;
            if (intervals.size() > degree) return -2;
            double (*pairs)[2] = nullptr;
            const int status = reserve(context, intervals.size(), &pairs);
            if (status != 0) return status;
            if (!pairs) return -1;
            for (std::size_t i = 0; i < intervals.size(); ++i) {
                pairs[i][0] = intervals[i].first.doubleValue();
                pairs[i][1] = intervals[i].second.doubleValue();
                if (!std::isfinite(pairs[i][0]) || !std::isfinite(pairs[i][1]) ||
                    pairs[i][0] > pairs[i][1]) return -2;
            }
            return 0;
        });
}

extern "C" int ec_bivariate_eval(
    const std::int64_t *coefficients,
    std::size_t x_count,
    std::size_t y_count,
    std::int64_t x,
    std::int64_t y,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (!coefficients || !x_count || !y_count) return -1;
        const CORE::BiPoly<CORE::BigInt> value =
            bivariate(coefficients, x_count, y_count, RowAxis::Y);
        const CORE::BigInt result = value.eval(
            CORE::BigInt(std::to_string(x)), CORE::BigInt(std::to_string(y)));
        return publish(out, render(result));
    });
}

extern "C" int ec_bivariate_resultant(
    int eliminate_y,
    const std::int64_t *left,
    const std::int64_t *right,
    std::size_t x_count,
    std::size_t y_count,
    std::int64_t retained_value,
    OracleTextReceiver out) {
    return text_query(out, [&]() -> int {
        if (eliminate_y != 0 && eliminate_y != 1) return -1;
        if (!left || !right || !x_count || !y_count) return -1;
        const auto axis = eliminate_y ? RowAxis::Y : RowAxis::X;
        auto a = bivariate(left, x_count, y_count, axis);
        auto b = bivariate(right, x_count, y_count, axis);
        // resY uses a signed product of the eliminated degrees for parity.
        const std::size_t count = eliminate_y ? y_count : x_count;
        if (!degree_product_fits(count, count) &&
            !degree_product_fits(a.getTrueYdegree() + 1, b.getTrueYdegree() + 1))
            return -6;
        const auto resultant = CORE::resY(a, b);
        return publish(out, render(resultant.eval(CORE::BigInt(std::to_string(retained_value)))));
    });
}

extern "C" int ec_empty_circle_triples(
    const std::int64_t *xy,
    std::size_t point_count,
    int (*receive)(void *, const std::uint32_t *, std::size_t),
    void *context) {
    if (!receive || !context || (!xy && point_count != 0)) return -1;
    if (!exactcore_hyper_comparison::indices_fit(point_count) ||
        point_count > std::numeric_limits<std::ptrdiff_t>::max() / (2 * sizeof(*xy)))
        return -6;
    if (point_count < 3) return 0;
    try {
        std::vector<CORE::Expr> x(point_count), y(point_count);
        for (std::size_t index = 0; index < point_count; ++index) {
            x[index] = integer_expression(xy[2 * index]);
            y[index] = integer_expression(xy[2 * index + 1]);
        }
        const auto cells = exactcore_hyper_comparison::exhaustive_empty_circle_complex(x, y);
        return cells.empty() ? 0 : receive(context, cells.data(), cells.size());
    } catch (const std::length_error &) {
        return -6;
    } catch (const std::bad_alloc &) {
        return -5;
    } catch (...) {
        return -4;
    }
}
