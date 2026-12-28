#ifndef EXACTCORE_COMPARISON_TRIANGLE_QUERY_H
#define EXACTCORE_COMPARISON_TRIANGLE_QUERY_H

#include "spatial_inputs.h"

namespace comparison_spatial {

// CORE's Boolean visits edges of ABC against DEF. Even if the planes
// differ, a single edge in DEF can reach the unsafe polygon clipper.
inline bool has_coplanar_edge(const ::Triangle3d &abc, const ::Triangle3d &def) {
    const bool a = def.isCoplanar(abc.V1());
    const bool b = def.isCoplanar(abc.V2());
    return (a && b) || ((a || b) && def.isCoplanar(abc.V3()));
}

// Validate once, then either run the native predicate or retain its
// operands by value. No closure borrows the caller's coordinate buffer.
template <typename Consumer>
int triangle_query(int op, std::size_t count, const std::int64_t *p,
                   ::Point3d (*point)(const std::int64_t *), Consumer consume) {
    if (!p || op < 0 || op > 6) return -2;
    const std::size_t required = op < 4 ? 12 : (op < 6 ? 15 : 18);
    if (count != required) return -2;
    if (op == 5 && !direction(p + 9)) return -3;

    const ::Triangle3d abc(point(p), point(p + 3), point(p + 6));
    if (abc.normal().isZero()) return -3;
    const auto d = point(p + 9);
    switch (op) {
        case 0: return consume([abc, d]() { return abc.isCoplanar(d); });
        case 1: return consume([abc, d]() { return abc.contains(d); });
        case 2: return consume([abc, d]() { return abc.isOnEdge(d); });
        case 3:
            // inside asserts coplanarity, even when NDEBUG hides the check.
            if (!abc.isCoplanar(d)) return -3;
            return consume([abc, d]() { return abc.inside(d); });
    }
    const auto e = point(p + 12);
    if (op == 4) {
        const ::Segment3d de(d, e);
        return consume([abc, de]() { return abc.do_intersect(de); });
    }
    if (op == 5) {
        const ::Line3d de(d, e);
        return consume([abc, de]() { return abc.do_intersect(de); });
    }
    const ::Triangle3d def(d, e, point(p + 15));
    if (def.normal().isZero()) return -3;
    if (has_coplanar_edge(abc, def)) return -9;
    return consume([abc, def]() { return abc.do_intersect(def); });
}

} // namespace comparison_spatial
#endif
