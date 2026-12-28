#ifndef EXACTCORE_COMPARISON_COMPLEX_INPUTS_H
#define EXACTCORE_COMPARISON_COMPLEX_INPUTS_H

// Include after CORE's scalar macros have been removed. The one-shot
// text adapter and retained fixtures use exactly the same input grammar.
#include <stdexcept>

namespace comparison_input {
inline CORE::BigRat rational(const char *text) {
    // The pinned string constructor discards the parse status and calls
    // canonicalize even on a zero denominator. Keep its GMP base detection.
    CORE::BigRat value;
    if (!text || value.set(text, 0) != 0 || mpz_sgn(mpq_denref(value.mp())) == 0)
        throw std::invalid_argument("invalid rational input");
    value.canonicalize();
    return value;
}

using Cartesian = ComplexT<CORE::BigRat>;

// CORE RefCounting.h drops an owner before a throwing copy allocation.
// Give += and -= their own components so they never detach shared state.
inline CORE::BigRat independent(const CORE::BigRat &input) {
    CORE::BigRat result;
    mpq_set(result.mp(), input.mp());
    return result;
}

// The two adapters reject a zero divisor before invoking CORE.
inline Cartesian combine(int operation, const Cartesian &a, const Cartesian &b) {
    switch (operation) {
        case 0:
        case 1: {
            Cartesian result(independent(a.re()), independent(a.im()));
            if (operation == 0) result += b;
            else result -= b;
            return result;
        }
        case 2: return a * b;
        case 3: return a / b;
        default: throw std::invalid_argument("unknown Cartesian operation");
    }
}

// ComplexT::mod takes a square root. The rational comparison instead
// observes the sum of squares directly, including when the root is irrational.
inline CORE::BigRat norm_squared(const Cartesian &z) {
    return z.re() * z.re() + z.im() * z.im();
}
} // namespace comparison_input

#endif
