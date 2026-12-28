#ifndef EXACTCORE_COMPARISON_LINEAR_INPUTS_H
#define EXACTCORE_COMPARISON_LINEAR_INPUTS_H

// Included after CORE's double and long macros are removed. Both the
// retained fixtures and the one-shot adapter supply checked dimensions.
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

namespace comparison_linear {

inline CORE::BigRat component(std::int64_t value) {
    if (std::numeric_limits<long>::digits >= std::numeric_limits<std::int64_t>::digits)
        return CORE::BigRat(static_cast<long>(value));
    return CORE::BigRat(CORE::BigInt(std::to_string(value)));
}

// Fill the native containers directly. No intermediate rational array
// needs to coexist with the native copy.
inline VectorT<CORE::BigRat> vector(const std::int64_t *values, int count) {
    // The fixed triple constructor fills the components without a zero pass.
    if (count == 3)
        return VectorT<CORE::BigRat>(component(values[0]), component(values[1]),
                                     component(values[2]));
    VectorT<CORE::BigRat> result(count);
    for (int i = 0; i < count; ++i) result[i] = component(values[i]);
    return result;
}

// Both paths project a completed rational dot product. The pinned
// VectorT friend declaration and free dotProduct template disagree.
inline double dot_projection(const VectorT<CORE::BigRat> &a,
                             const VectorT<CORE::BigRat> &b) {
    CORE::BigRat result(0);
    for (int i = 0; i < a.dimension(); ++i) result += a[i] * b[i];
    return result.doubleValue();
}

// Accumulate in a single rational. A chain of Expr additions can
// exhaust the thread stack during evaluation or destruction. Read one
// component at a time to preserve the direct adapter's size_t indexing.
template <class Read>
double norm_projection(std::size_t count, Read read) {
    CORE::BigRat sum(0);
    for (std::size_t i = 0; i < count; ++i) {
        const auto &value = read(i);
        sum += value * value;
    }
    return sqrt(CORE::Expr(sum)).doubleValue();
}

inline MatrixT<CORE::BigRat> matrix(const std::int64_t *values, int order) {
    MatrixT<CORE::BigRat> result(order);
    for (int i = 0; i < order; ++i)
        for (int j = 0; j < order; ++j)
            result(i, j) = component(values[i * order + j]);
    return result;
}

// The numeric values cross the C ABI. A zero report can come from an
// invertible input. A nonzero report can scale the wrong block.
enum class InverseCheck { zero_divisor = 0, failed_identity = 1, verified = 2 };

// Consume the raw block in place. Do not infer success from the reported
// determinant or rounded coefficients. Both products use exact rationals.
inline InverseCheck normalize_and_check(const MatrixT<CORE::BigRat> &input,
                                        const CORE::BigRat &divisor,
                                        MatrixT<CORE::BigRat> &block) {
    if (divisor == 0) return InverseCheck::zero_divisor;
    block *= CORE::BigRat(1) / divisor;
    const auto unit = identity<CORE::BigRat>(input.dimension_1());
    const bool left = (input * block) == unit;
    const bool right = (block * input) == unit;
    return left && right ? InverseCheck::verified : InverseCheck::failed_identity;
}

} // namespace comparison_linear
#endif
