// In the archived betweenness and plane probes the adapters received
// different queries. Other numbered runs often stopped at a classifier,
// determinant or orientation without reducing it to the named result.
export function measurementWarning(operation) {
  // The old cubic returned opposite signs. Both Rust count paths ran
  // isolation without projecting the report or applying the interval.
  if (operation === "polynomial.discriminant") return "historical-mismatch";
  if (operation === "polynomial.root_count" || operation === "polynomial.root_count_interval") {
    return "historical-proxy";
  }
  if (operation === "polynomial.cubic_discriminant" || operation === "polynomial.resultant") {
    return "divergent-family";
  }
  if (operation === "polynomial.root_isolation" || operation === "polynomial.isolate_cubic") {
    return "adapted";
  }
  if (operation === "geometry2.between" || /^geometry3\.plane_relation_[0-7]$/.test(operation)) {
    return "historical-mismatch";
  }
  if (/^geometry[23]\.(line|segment)_relation_[0-4]$/.test(operation)) return "historical-proxy";

  // Keep the axis queries and current line and plane cases qualified by
  // their external families. Construction and distance have separate rows.
  if (/^geometry2\.lines?_/.test(operation) &&
      !["geometry2.line_intersection", "geometry2.line_point_distance"].includes(operation)) {
    return "divergent-family";
  }
  if (/^geometry3\.planes?_/.test(operation) && operation !== "geometry3.plane_point_distance") {
    return "divergent-family";
  }

  // The old triangle containment point was off-plane and the Rust line
  // test used a finite segment.
  if (/^geometry3\.triangle_relation_[135]$/.test(operation)) return "historical-mismatch";
  if (operation.startsWith("geometry3.triangle_")) return "divergent-family";
}
