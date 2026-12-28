#ifndef EXACTCORE_COMPARISON_REAL_INPUTS_H
#define EXACTCORE_COMPARISON_REAL_INPUTS_H

#include <cstdint>
#include <stdexcept>

namespace real_input {
// The adapter validates rational domains first and reduces large acos
// arguments separately. The retained unary fixture always uses 1/3.
inline CORE::Expr unary(int operation, const CORE::Expr &value, std::uint32_t root_degree) {
    switch (operation) {
        case 0: return -value;
        case 1: return CORE::abs(value);
        case 2: return sqrt(value);
        case 3: return cbrt(value);
        case 4: return root(value, root_degree);
        case 5: return exp(value);
        case 6: return log(value);
        case 7: return log2(value);
        case 8: return log10(value);
        case 9: return sin(value);
        case 10: return cos(value);
        case 11: return tan(value);
        case 12: return asin(value);
        case 13: return acos(value);
        case 14: return atan(value);
        case 15: return value * value;
        case 16: return exp2(value);
        case 17: return exp10(value);
        case 18: return cot(value);
        default: throw std::invalid_argument("unknown unary expression");
    }
}

inline CORE::Expr binary(int operation, const CORE::Expr &a, const CORE::Expr &b) {
    switch (operation) {
        case 0: return a + b;
        case 1: return a - b;
        case 2: return a * b;
        case 3: return a / b;
        default: throw std::invalid_argument("unknown binary expression");
    }
}

inline CORE::Expr constant(int operation) {
    switch (operation) {
        case 0: return CORE::pi();
        case 1: return CORE::e();
        default: throw std::invalid_argument("unknown real constant");
    }
}
} // namespace real_input
#endif
