// The archived containment queries used an off-plane point. The old line
// comparison timed a finite segment on Hyper. Keep these distinct from the
// remaining fixtures in a family with documented external predicate errors.
export function triangleStatus(operation) {
  if (/^geometry3\.triangle_relation_[135]$/.test(operation)) return "historical-mismatch";
  if (operation.startsWith("geometry3.triangle_")) return "divergent-family";
}
