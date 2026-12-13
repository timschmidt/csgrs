// C++ consumer of the packaged csgrs-ffi library through bindings/cpp:
// drill a 12-unit cube with a 4 x 4 bar and check projected bounds and
// edge pairing and oriented boundary patch areas.
#include "csgrs.hpp"
#include "indexed_edges.h"

#include <cstdio>

int main() {
  using Mesh = csgrs::TriangleMeshF64;
  const Mesh body = Mesh::cube(12.0);
  const Mesh part = body.difference(
      Mesh::cuboid(4.0, 4.0, 16.0).translate(4.0, 4.0, -2.0));

  const auto bounds = part.bounding_box();
  if (!bounds || bounds->mins.x != 0.0 || bounds->mins.y != 0.0 || bounds->mins.z != 0.0 ||
      bounds->maxs.x != 12.0 || bounds->maxs.y != 12.0 || bounds->maxs.z != 12.0) {
    std::fprintf(stderr, "unexpected bounds\n");
    return 1;
  }

  auto buffers = part.vertices_and_indices();
  const bool drilled = drilled_cube_surface(&buffers);
  const size_t triangles = buffers.index_len;
  csgrs::F64::mesh_buffers_free(buffers);
  auto uncut = body.vertices_and_indices();
  const bool accepted_uncut = drilled_cube_surface(&uncut);
  csgrs::F64::mesh_buffers_free(uncut);
  if (!drilled || accepted_uncut || !edge_controls_pass()) {
    std::fprintf(stderr, "drilled surface check failed (%zu triangles)\n", triangles);
    return 1;
  }
  std::printf("c++: %zu triangles, paired edges and oriented bore walls\n", triangles);
  return 0;
}
