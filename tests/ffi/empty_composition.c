/* Compile and run against the actual csgrs-ffi library and public C header. */
#include "mesh_checks.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef csgrs_status_t (*boolean_fn)(const csgrs_triangle_mesh_t *,
                                   const csgrs_triangle_mesh_t *,
                                   csgrs_triangle_mesh_t **);

int main(void) {
  csgrs_triangle_mesh_t *cube = NULL, *empty = NULL, *open = NULL;
  assert(csgrs_triangle_mesh_f64_cube(1, &cube) == CSGRS_STATUS_OK);
  assert(csgrs_triangle_mesh_f64_difference(cube, cube, &empty) == CSGRS_STATUS_OK);
  check_empty(empty);
  const csgrs_vec3_f64_t points[] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
  const size_t indices[] = {0, 1, 2}, offsets[] = {0, 3};
  assert(csgrs_triangle_mesh_f64_polyhedron(points, 3, indices, 3, offsets, 2, &open)
         == CSGRS_STATUS_OK);
  const boolean_fn operations[] = {
      csgrs_triangle_mesh_f64_union, csgrs_triangle_mesh_f64_intersection,
      csgrs_triangle_mesh_f64_difference, csgrs_triangle_mesh_f64_xor};
  for (size_t operation = 0; operation < 4; ++operation) {
    for (int empty_on_left = 0; empty_on_left < 2; ++empty_on_left) {
      csgrs_triangle_mesh_t *result = NULL, *next = NULL;
      assert(operations[operation](empty_on_left ? empty : cube,
                                   empty_on_left ? cube : empty, &result) == CSGRS_STATUS_OK);
      if (operation == 1 || (operation == 2 && empty_on_left)) {
        check_empty(result);
        assert(csgrs_triangle_mesh_f64_union(result, cube, &next) == CSGRS_STATUS_OK);
        check_unit_box(next);
      } else {
        check_unit_box(result);
        assert(csgrs_triangle_mesh_f64_difference(result, cube, &next) == CSGRS_STATUS_OK);
        check_empty(next);
      }
      csgrs_triangle_mesh_free(next);
      csgrs_triangle_mesh_free(result);
      result = NULL;
      assert(operations[operation](empty_on_left ? empty : open,
                                   empty_on_left ? open : empty, &result)
             == CSGRS_STATUS_VALIDATION_FAILED);
      assert(result == NULL);
      assert(strcmp(csgrs_last_error_message(), empty_on_left
                    ? "input mesh 1 has 3 boundary edges"
                    : "input mesh 0 has 3 boundary edges") == 0);
    }
  }
  csgrs_triangle_mesh_free(open);
  csgrs_triangle_mesh_free(empty);
  csgrs_triangle_mesh_free(cube);
  puts("C consumer: empty composition, exact box boundaries/volume, and visible failures passed");
  return 0;
}
