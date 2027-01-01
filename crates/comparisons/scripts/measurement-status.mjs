// In the archived betweenness and plane probes the adapters received
// different queries. Other numbered runs often stopped at a classifier,
// determinant or orientation without reducing it to the named result.
export function measurementWarning(operation, tier = "retained") {
  // Only the archived one-shot CORE call projected entries. Both
  // retained loops stopped at their native result objects.
  if (/^vector[234]\.(dot|norm|add|subtract)$/.test(operation) ||
      operation === "vector3.cross" ||
      /^matrix[34]\.(add|subtract|multiply|transpose)$/.test(operation) ||
      ["vector2.wedge", "geometry2.area", "geometry3.volume"].includes(operation)) {
    return tier === "adapter" ? "historical-mismatch" : "historical-proxy";
  }
  // The native vector templates fail to instantiate. Both adapter tiers
  // compose rational products and sums and project their scalar result.
  if (/^vector[234]\.(dot|norm)_projection$/.test(operation)) return "adapted";
  // Archived CORE runs stopped at the raw block and scalar. Exact
  // product checks qualify the new fixtures, but the pivot defect remains.
  if (/^matrix[34]\.inverse$/.test(operation)) return "historical-mismatch";
  if (/^matrix[34]\.(determinant(_projection)?|inverse_products)$/.test(operation)) return "divergent-family";

  // Only the old one-shot CORE path forced a binary64 approximation.
  if (operation.startsWith("real.") && [
    "negate", "absolute", "sqrt", "cbrt", "root_n", "exp", "ln", "log2", "log10",
    "sin", "cos", "tan", "asin", "acos", "atan", "square", "exp2", "exp10", "cot",
    "add", "subtract", "multiply", "divide", "powi", "pi", "e",
  ].includes(operation.slice(5))) {
    return tier === "adapter" ? "historical-mismatch" : "historical-proxy";
  }
  if (operation === "real.acos.checked") return "divergent-family";

  // The old native and Rust loops could discard unevaluated distances.
  // The checked one-shot call delivers a rounded projection. Both retained
  // calls now verify the positive root against an exact rational square.
  if (/^geometry(2\.(line|segment)_point|3\.((line|segment|plane)_)?point)_distance(\.checked)?$/.test(operation)) {
    if (!operation.endsWith(".checked")) {
      return tier === "adapter" ? "historical-mismatch" : "historical-proxy";
    }
    return tier === "adapter" ? "adapted" : undefined;
  }

  // Checked fixtures add result validation and retain all Rust inputs.
  // The family limitations also apply to the archived measurements.
  operation = operation.replace(/\.checked$/, "");
  // The positive fixture passes. CORE reports the wrong sign after
  // raw inversion of a negative fraction until normalized.
  if (operation === "rational.reciprocal") return "divergent-family";
  // ComplexT supplies the modulus. Its square is composed from BigRat components.
  if (operation === "complex.norm_squared") return "adapted";
  if (operation === "geometry2.circle_line" || operation === "geometry2.circle_segment" ||
      operation === "curve.line_side" || operation.startsWith("mesh.triangle_") ||
      operation === "path.circle_segment_intersection") return "divergent-family";

  // The independent planar oracle returns triples. Hypertri also returns
  // the input sites, dimension and predicate certainty.
  if (operation === "triangulation.delaunay_complex") return "adapted";

  // A native dimension, metric or betweenness test can omit the actual
  // parameters, boundary witnesses or order delivered by the Rust API.
  if ([
    "geometry2.circle_circle_distance",
    "curve.line_intersection_topology", "curve.line_intersection_witness",
    "curve.segment_dispatch", "curve.supporting_line_circle", "curve.circle_circle_relation",
    "path.line_axis_classification", "path.line_parameter_order",
    "path.circle_point_membership", "path.circle_circle_relation",
  ].includes(operation)) return "adapted";

  // Archived resY calls consumed their inputs and returned zero after
  // the first iteration. The adapter rebuilt its inputs, but neither
  // archived Rust loop evaluated the elimination report at the site.
  if (operation === "bivariate.resultant") {
    return tier === "adapter" ? "historical-proxy" : "historical-mismatch";
  }
  if (/^polynomial\.binary_[0-4]$/.test(operation) ||
      ["polynomial.derivative", "polynomial.gcd", "polynomial.square_free"].includes(operation)) {
    return "historical-proxy";
  }
  // The signed chain uses different reductions. The pinned native
  // family can skip a padded divisor and fail to terminate in gcd.
  if (operation === "polynomial.monic_remainder_at_7" || operation === "polynomial.gcd_degree") {
    return "divergent-family";
  }

  // The old cubic returned opposite signs. Both Rust count paths ran
  // isolation without projecting the report or applying the interval.
  if (operation === "polynomial.discriminant") return "historical-mismatch";
  if (operation === "polynomial.root_count" || operation === "polynomial.root_count_interval") {
    return "historical-proxy";
  }
  if (["polynomial.cubic_discriminant", "polynomial.resultant",
       "polynomial.shared_factor_resultant"].includes(operation)) {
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
      operation !== "geometry2.line_intersection") {
    return "divergent-family";
  }
  if (/^geometry3\.planes?_/.test(operation)) {
    return "divergent-family";
  }

  // The old triangle containment point was off-plane and the Rust line
  // test used a finite segment.
  if (/^geometry3\.triangle_relation_[135]$/.test(operation)) return "historical-mismatch";
  if (operation.startsWith("geometry3.triangle_")) return "divergent-family";
}
