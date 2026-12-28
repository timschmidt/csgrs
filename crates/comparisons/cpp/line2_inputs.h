#ifndef EXACTCORE_COMPARISON_LINE2_INPUTS_H
#define EXACTCORE_COMPARISON_LINE2_INPUTS_H

#include <cstddef>
#include <cstdint>

namespace comparison_lines {

// Lengths count signed coordinates, not points. Reject unknown selectors
// before inspecting the borrowed range, even for a zero count.
inline std::size_t line_count(int op) {
    if (op == 5 || op == 6) return 4;
    if (op == 0 || op == 1) return 6;
    return op >= 2 && op <= 4 ? 8 : 0;
}

inline std::size_t segment_count(int op) {
    return op == 0 ? 6 : (op >= 1 && op <= 3 ? 8 : 0);
}

inline bool proper(const std::int64_t *p) {
    return p[0] != p[2] || p[1] != p[3];
}

// Only predicates using a supporting direction require positive length.
// Raw segment reports also characterize CORE's collapsed segments.
inline bool directions(const std::int64_t *p, std::size_t count) {
    return proper(p) && (count != 8 || proper(p + 4));
}

} // namespace comparison_lines
#endif
