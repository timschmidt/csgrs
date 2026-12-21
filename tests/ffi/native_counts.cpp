// Exercise implicit arithmetic conversions at the C++ boundary, before size_t.
#include "csgrs.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <string>

/// Require a field-specific validation error instead of a converted resolution.
template<class Construct>
void invalid(const char *field, Construct construct) {
  try {
    construct();
    assert(false);
  } catch (const csgrs::error &error) {
    assert(error.status() == CSGRS_STATUS_VALIDATION_FAILED);
    assert(std::string(error.what()).find(field) != std::string::npos);
  }
}

int main() {
  using Mesh = csgrs::TriangleMesh<csgrs::F64>;
  using Region = csgrs::CurveRegion<csgrs::F64>;
  const auto empty = Region::square(0);
  invalid("segments", [] { return Mesh::sphere(1, 3.5, 2); });
  invalid("stacks", [] { return Mesh::sphere(0, 3u, -1); });
  invalid("segments", [] { return Mesh::cylinder(1, -1, -1L); });
  invalid("segments", [] { return Region::circle(1, 3.5f); });
  invalid("segments", [&] { return empty.revolve(90, 2.5L); });
  invalid("segments", [&] { return empty.revolve_solid(90, -2); });
  for (const double value : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             std::ldexp(1.0, std::numeric_limits<std::size_t>::digits)}) {
    invalid("segments", [&] { return Region::circle(0, value); });
  }
  // The size_t entry point is still available to callers taking its address.
  Region (*circle)(double, std::size_t) = &Region::circle;
  assert(!circle(0, 3).bounding_box());
  assert(!Mesh::sphere(0, 3.0, 2).bounding_box());
  assert(Mesh::cylinder(1, -1, 3u).bounding_box()->mins.z == -1);
  assert(!empty.revolve(90, 2.0).bounding_box());
}
