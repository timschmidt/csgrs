#ifndef EXACTCORE_COMPARISON_RATIONAL_INPUTS_H
#define EXACTCORE_COMPARISON_RATIONAL_INPUTS_H

// Include after CORE's scalar macros have been removed.
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace comparison_input {
// Use the machine constructor only when long covers every signed input.
// On narrower targets the decimal spelling preserves the full coordinate.
inline CORE::BigInt integer(std::int64_t value) {
    if (std::numeric_limits<long>::digits >= std::numeric_limits<std::int64_t>::digits)
        return CORE::BigInt(static_cast<long>(value));
    return CORE::BigInt(std::to_string(value));
}

inline CORE::BigRat rational(const char *text) {
    // The pinned string constructor discards the parse status and calls
    // canonicalize even on a zero denominator. Keep its GMP base detection.
    CORE::BigRat value;
    if (!text || value.set(text, 0) != 0 || mpz_sgn(mpq_denref(value.mp())) == 0)
        throw std::invalid_argument("invalid rational input");
    value.canonicalize();
    return value;
}

// Both callers validate the selector and exclude division by zero.
inline CORE::BigRat binary(int op, const CORE::BigRat &a, const CORE::BigRat &b) {
    switch (op) {
        case 0: return a + b;
        case 1: return a - b;
        case 2: return a * b;
        case 3: return a / b;
        default: throw std::invalid_argument("unknown rational binary operation");
    }
}

// The caller excludes reciprocal of zero. Negative reciprocals can
// have a negative denominator in the pinned CORE. Normalize before
// publication or check the raw components in the retained probe.
inline CORE::BigRat unary(int op, const CORE::BigRat &value) {
    switch (op) {
        case 0: return -value;
        case 1: {
            CORE::BigRat result;
            result.abs(value);
            return result;
        }
        case 2: return value.reciprocal();
        default: throw std::invalid_argument("unknown rational unary operation");
    }
}

inline int order(const CORE::BigRat &a, const CORE::BigRat &b) {
    return a < b ? -1 : (a > b ? 1 : 0);
}
} // namespace comparison_input

#endif
