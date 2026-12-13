/* Drill a 12-unit cube through the packaged C API and check its projected
 * bounds, indexed edge pairing and the areas of the ten boundary patches. */
#include "indexed_edges.h"

#include <stdio.h>

/* Borrow the library's current error message before releasing the owned handles. */
static int fail(const char *step, csgrs_status_t status) {
  const char *message = csgrs_last_error_message();
  fprintf(stderr, "%s failed with status %d: %s\n", step, (int)status,
          message ? message : "(no message)");
  return 1;
}

/* Consume the returned bounds and array descriptor while the mesh is live. */
static int check_part(const csgrs_triangle_mesh_t *part, int expect_bore) {
  csgrs_aabb3_f64_t bounds;
  csgrs_status_t status = csgrs_triangle_mesh_f64_bounding_box(part, &bounds);
  if (status != CSGRS_STATUS_OK) return fail("bounding box", status);
  if (bounds.mins.x != 0.0 || bounds.mins.y != 0.0 || bounds.mins.z != 0.0 ||
      bounds.maxs.x != 12.0 || bounds.maxs.y != 12.0 || bounds.maxs.z != 12.0) {
    fprintf(stderr, "unexpected bounds\n");
    return 1;
  }

  csgrs_triangle_mesh_buffers_f64_t buffers;
  status = csgrs_triangle_mesh_f64_vertices_and_indices(part, &buffers);
  if (status != CSGRS_STATUS_OK) return fail("vertices and indices", status);
  size_t triangles = buffers.index_len;
  int drilled = drilled_cube_surface(&buffers);
  csgrs_triangle_mesh_buffers_f64_free(buffers);
  if (drilled != expect_bore || !edge_controls_pass()) {
    fprintf(stderr, "drilled surface check failed (%zu triangles)\n", triangles);
    return 1;
  }
  if (expect_bore) printf("ffi: %zu triangles, paired edges and oriented bore walls\n", triangles);
  return 0;
}

int main(void) {
  csgrs_triangle_mesh_t *body = NULL, *bar = NULL, *drill = NULL, *part = NULL;
  csgrs_status_t status;
  int result;
  if ((status = csgrs_triangle_mesh_f64_cube(12.0, &body)) != CSGRS_STATUS_OK)
    result = fail("cube", status);
  else if ((status = csgrs_triangle_mesh_f64_cuboid(4.0, 4.0, 16.0, &bar)) != CSGRS_STATUS_OK)
    result = fail("cuboid", status);
  else if ((status = csgrs_triangle_mesh_f64_translate(bar, 4.0, 4.0, -2.0, &drill)) !=
           CSGRS_STATUS_OK)
    result = fail("translate", status);
  else if ((status = csgrs_triangle_mesh_f64_difference(body, drill, &part)) != CSGRS_STATUS_OK)
    result = fail("difference", status);
  else
    result = check_part(body, 0) || check_part(part, 1);

  csgrs_triangle_mesh_free(part);
  csgrs_triangle_mesh_free(drill);
  csgrs_triangle_mesh_free(bar);
  csgrs_triangle_mesh_free(body);
  return result;
}
