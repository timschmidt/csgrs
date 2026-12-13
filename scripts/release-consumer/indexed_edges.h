#ifndef CSGRS_RELEASE_INDEXED_EDGES_H
#define CSGRS_RELEASE_INDEXED_EDGES_H

#include "csgrs.h"
#include <stdlib.h>

/* Canonical endpoint order groups both traversals of one indexed edge. */
typedef struct {
  uint32_t low, high;
  int forward;
} release_edge;

/* Compare undirected endpoints without subtracting unsigned indices. */
static int compare_edge(const void *left, const void *right) {
  const release_edge *a = (const release_edge *)left;
  const release_edge *b = (const release_edge *)right;
  if (a->low != b->low) return a->low < b->low ? -1 : 1;
  return (a->high > b->high) - (a->high < b->high);
}

/* Accept a nonempty indexed surface when every edge has exactly two opposite
 * uses. Coordinate coincidence, vertex links and embedding are outside this check. */
static int paired_index_edges(const csgrs_triangle_u32_t *faces, size_t count,
                              size_t vertex_count) {
  if (!faces || count == 0 || count > SIZE_MAX / 3 / sizeof(release_edge)) return 0;
  size_t length = count * 3;
  release_edge *edges = (release_edge *)malloc(length * sizeof(*edges));
  if (!edges) return 0;

  for (size_t i = 0; i < count; ++i) {
    uint32_t v[3] = {faces[i].a, faces[i].b, faces[i].c};
    for (size_t k = 0; k < 3; ++k) {
      uint32_t a = v[k], b = v[(k + 1) % 3];
      if (a >= vertex_count || a == b) {
        free(edges);
        return 0;
      }
      release_edge edge = {a < b ? a : b, a < b ? b : a, a < b};
      edges[i * 3 + k] = edge;
    }
  }

  qsort(edges, length, sizeof(*edges), compare_edge);
  for (size_t i = 0; i < length; i += 2) {
    if (i + 1 == length || compare_edge(&edges[i], &edges[i + 1]) != 0 ||
        edges[i].forward == edges[i + 1].forward ||
        (i + 2 < length && compare_edge(&edges[i], &edges[i + 2]) == 0)) {
      free(edges);
      return 0;
    }
  }
  free(edges);
  return 1;
}

/* Check the ten oriented boundary patches of [0,12]^3 minus the through
 * column [4,8]^2. Use twice the projected area to avoid normalization.
 * The integer corners of this fixture give exactly representable products. */
static int drilled_cube_surface(const csgrs_triangle_mesh_buffers_f64_t *mesh) {
  const double planes[] = {0, 4, 8, 12};
  const double outward[] = {-1, 1, -1, 1};
  const double side = 2 * 12 * 12, wall = 2 * 4 * 12, cap = side - 2 * 4 * 4;
  const double expected[3][4] = {
      {side, wall, wall, side}, {side, wall, wall, side}, {cap, 0, 0, cap}};
  double areas[3][4] = {{0}};
  if (!mesh->vertices || !paired_index_edges(mesh->indices, mesh->index_len, mesh->vertex_len))
    return 0;
  for (size_t i = 0; i < mesh->index_len; ++i) {
    csgrs_triangle_u32_t face = mesh->indices[i];
    uint32_t indices[] = {face.a, face.b, face.c};
    double p[3][3];
    for (int j = 0; j < 3; ++j) {
      csgrs_vec3_f64_t v = mesh->vertices[indices[j]];
      p[j][0] = v.x;
      p[j][1] = v.y;
      p[j][2] = v.z;
    }
    int axis;
    for (axis = 0; axis < 3; ++axis)
      if (p[0][axis] == p[1][axis] && p[0][axis] == p[2][axis]) break;
    if (axis == 3) return 0;
    int plane;
    for (plane = 0; plane < 4; ++plane)
      if (p[0][axis] == planes[plane]) break;
    if (plane == 4 || expected[axis][plane] == 0) return 0;
    int u = (axis + 1) % 3, v = (axis + 2) % 3;
    for (int j = 0; j < 3; ++j) {
      if (!(0 <= p[j][u] && p[j][u] <= 12 && 0 <= p[j][v] && p[j][v] <= 12))
        return 0;
      /* On an inner x or y wall the other horizontal coordinate spans the bore. */
      if ((plane == 1 || plane == 2) && !(4 <= p[j][1 - axis] && p[j][1 - axis] <= 8))
        return 0;
    }
    double area = outward[plane] * ((p[1][u] - p[0][u]) * (p[2][v] - p[0][v]) -
                                    (p[1][v] - p[0][v]) * (p[2][u] - p[0][u]));
    if (!(area > 0)) return 0;
    areas[axis][plane] += area;
  }
  for (int axis = 0; axis < 3; ++axis)
    for (int plane = 0; plane < 4; ++plane)
      if (areas[axis][plane] != expected[axis][plane]) return 0;
  return 1;
}

/* Starting with a tetrahedron, repeat one face or the whole shell. Both
 * corruptions preserve reverse-edge presence. The latter also has even size. */
static int edge_controls_pass(void) {
  const csgrs_triangle_u32_t faces[] = {
      {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {2, 0, 3},
      {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {2, 0, 3}};
  return paired_index_edges(faces, 4, 4) && !paired_index_edges(faces, 5, 4) &&
         !paired_index_edges(faces, 8, 4) && !paired_index_edges(faces, 4, 3);
}
#endif
