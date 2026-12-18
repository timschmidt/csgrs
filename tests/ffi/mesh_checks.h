/* Independent boundary and empty-buffer checks for the C consumers. */
#ifndef CSGRS_TEST_MESH_CHECKS_H
#define CSGRS_TEST_MESH_CHECKS_H

#include "csgrs.h"
#include <assert.h>

static void check_empty(const csgrs_triangle_mesh_t *mesh) {
  csgrs_triangle_mesh_buffers_f64_t buffers;
  assert(csgrs_triangle_mesh_f64_vertices_and_indices(mesh, &buffers) == CSGRS_STATUS_OK);
  assert(buffers.vertex_len == 0 && buffers.index_len == 0);
  csgrs_triangle_mesh_buffers_f64_free(buffers);
}

static void check_unit_box(const csgrs_triangle_mesh_t *mesh) {
  csgrs_triangle_mesh_buffers_f64_t buffers;
  assert(csgrs_triangle_mesh_f64_vertices_and_indices(mesh, &buffers) == CSGRS_STATUS_OK);
  assert(buffers.index_len > 0);
  double six_volume = 0;
  for (size_t i = 0; i < buffers.vertex_len; ++i) {
    const csgrs_vec3_f64_t p = buffers.vertices[i];
    assert(p.x >= 0 && p.x <= 1 && p.y >= 0 && p.y <= 1 && p.z >= 0 && p.z <= 1);
  }
  for (size_t i = 0; i < buffers.index_len; ++i) {
    const csgrs_triangle_u32_t t = buffers.indices[i];
    assert(t.a < buffers.vertex_len && t.b < buffers.vertex_len && t.c < buffers.vertex_len);
    const csgrs_vec3_f64_t a = buffers.vertices[t.a];
    const csgrs_vec3_f64_t b = buffers.vertices[t.b];
    const csgrs_vec3_f64_t c = buffers.vertices[t.c];
    assert((a.x == b.x && b.x == c.x && (a.x == 0 || a.x == 1)) ||
           (a.y == b.y && b.y == c.y && (a.y == 0 || a.y == 1)) ||
           (a.z == b.z && b.z == c.z && (a.z == 0 || a.z == 1)));
    six_volume += a.x * (b.y * c.z - b.z * c.y) +
                  a.y * (b.z * c.x - b.x * c.z) +
                  a.z * (b.x * c.y - b.y * c.x);
  }
  assert(six_volume == 6); /* The coordinates here are exact binary64 integers. */
  csgrs_triangle_mesh_buffers_f64_free(buffers);
}

#endif
