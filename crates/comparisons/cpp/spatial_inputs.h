#ifndef EXACTCORE_COMPARISON_SPATIAL_INPUTS_H
#define EXACTCORE_COMPARISON_SPATIAL_INPUTS_H

#include <cstddef>
#include <cstdint>

namespace comparison_spatial {

// Counts are individual XYZ components. Zero marks an unknown selector.
inline std::size_t line_count(int op) {
    return op == 0 ? 9 : (op >= 1 && op <= 4 ? 12 : 0);
}

inline std::size_t segment_count(int op) {
    return op == 0 ? 9 : (op >= 1 && op <= 3 ? 12 : 0);
}

inline std::size_t plane_count(int op) {
    if (op < 0 || op > 7) return 0;
    return op < 2 ? 12 : (op < 6 ? 15 : 18);
}

// Compare endpoints directly. A signed difference could overflow.
inline bool direction(const std::int64_t *p) {
    return p[0] != p[3] || p[1] != p[4] || p[2] != p[5];
}

inline bool lines(int op, const std::int64_t *p) {
    return direction(p) && (op == 0 || direction(p + 6));
}

} // namespace comparison_spatial
#endif
