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
