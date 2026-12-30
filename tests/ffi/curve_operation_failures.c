#include "csgrs.h"
#include <assert.h>
#include <float.h>
#include <stdio.h>
#include <string.h>

int main(void) {
  csgrs_curve_region_t *square = NULL, *rotated = NULL, *restored = NULL;
  assert(csgrs_curve_region_f64_square(2, &square) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_rotate(square, 0, 0, 13, &rotated) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_rotate(rotated, 0, 0, -13, &restored) == CSGRS_STATUS_OK);
  typedef csgrs_status_t (*operation)(const csgrs_curve_region_t *, const csgrs_curve_region_t *, csgrs_curve_region_t **);
  const operation operations[] = {csgrs_curve_region_f64_union, csgrs_curve_region_f64_difference,
    csgrs_curve_region_f64_intersection, csgrs_curve_region_f64_xor};
  // The original two-rotation identity is now certified. Preserve all four
  // set expectations before exercising an independently unresolved identity.
  for (size_t i = 0; i < sizeof(operations) / sizeof(operations[0]); ++i) {
    csgrs_curve_region_t *output = NULL;
    csgrs_aabb3_f64_t bounds;
    assert(operations[i](square, restored, &output) == CSGRS_STATUS_OK);
    const csgrs_status_t status = csgrs_curve_region_f64_bounding_box(output, &bounds);
    if (i == 1 || i == 3) {
      assert(status == CSGRS_STATUS_NO_BOUNDS);
    } else {
      assert(status == CSGRS_STATUS_OK);
      assert(bounds.mins.x == 0 && bounds.mins.y == 0 && bounds.maxs.x == 2 && bounds.maxs.y == 2);
    }
    csgrs_curve_region_free(output);
  }
  csgrs_curve_region_t *turned = NULL, *composed = NULL, *opaque = NULL;
  assert(csgrs_curve_region_f64_rotate(square, 0, 0, 13.1, &turned) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_rotate(turned, 0, 0, 0.5, &composed) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_rotate(composed, 0, 0, -(13.1 + 0.5), &opaque) == CSGRS_STATUS_OK);
  for (size_t i = 0; i < sizeof(operations) / sizeof(operations[0]); ++i) {
    csgrs_curve_region_t *output = NULL;
    assert(operations[i](square, opaque, &output) == CSGRS_STATUS_PREDICATE_UNDECIDED);
    assert(output == NULL);
    assert(strstr(csgrs_last_error_message(), "blocked by Predicate") != NULL);
  }
  csgrs_triangle_mesh_t *mesh = NULL;
  assert(csgrs_curve_region_f64_revolve(square, 360, 1, &mesh) == CSGRS_STATUS_VALIDATION_FAILED);
  assert(mesh == NULL && strcmp(csgrs_last_error_message(), "segments must not be less than 2") == 0);

  csgrs_curve_region_t *wide = NULL, *crossing = NULL;
  assert(csgrs_curve_region_f64_rectangle(5, 2, &wide) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_translate(wide, -2, 0, 0, &crossing) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_revolve(crossing, 270, 3, &mesh) == CSGRS_STATUS_VALIDATION_FAILED);
  assert(mesh == NULL);
  assert(csgrs_curve_region_f64_revolve_solid(crossing, 0, 3, &mesh) == CSGRS_STATUS_VALIDATION_FAILED);
  assert(mesh == NULL);
  assert(csgrs_curve_region_f64_revolve_solid(crossing, 270, 3, &mesh) == CSGRS_STATUS_OK);
  assert(mesh != NULL);
  assert(csgrs_curve_region_f64_revolve_solid(crossing, 270, 3, NULL) == CSGRS_STATUS_NULL_POINTER);
  csgrs_triangle_mesh_free(mesh);
  mesh = NULL;
  csgrs_curve_region_free(crossing);
  csgrs_curve_region_free(wide);

  csgrs_curve_region_t *large = NULL, *scaled = NULL;
  assert(csgrs_curve_region_f64_square(DBL_MAX, &large) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_scale(large, 2, 2, 1, &scaled) == CSGRS_STATUS_OK);
  csgrs_region_profiles_f64_t profiles = {NULL, 17, NULL, 19, NULL, 23};
  assert(csgrs_curve_region_f64_region_profiles(scaled, &profiles) == CSGRS_STATUS_VALIDATION_FAILED);
  assert(profiles.points == NULL && profiles.point_len == 17);
  assert(profiles.ring_offsets == NULL && profiles.ring_offset_len == 19);
  assert(profiles.region_offsets == NULL && profiles.region_offset_len == 23);
  assert(strstr(csgrs_last_error_message(), "finite projection point is not finite") != NULL);

  // A failed projection cannot hide an invalid destination. The same
  // output record remains usable for a square with one square hole.
  assert(csgrs_curve_region_f64_region_profiles(scaled, NULL) == CSGRS_STATUS_NULL_POINTER);
  csgrs_curve_region_t *outer = NULL, *inner = NULL, *frame = NULL;
  assert(csgrs_curve_region_f64_square(4, &outer) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_translate(square, 1, 1, 0, &inner) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_difference(outer, inner, &frame) == CSGRS_STATUS_OK);
  csgrs_curve_region_free(inner);
  csgrs_curve_region_free(outer);
  assert(csgrs_curve_region_f64_region_profiles(frame, &profiles) == CSGRS_STATUS_OK);
  csgrs_curve_region_free(frame);
  assert(profiles.point_len == 10 && profiles.ring_offset_len == 3);
  assert(profiles.region_offset_len == 2);
  assert(profiles.region_offsets[0] == 0 && profiles.region_offsets[1] == 2);
  for (size_t ring = 0; ring < 2; ++ring) {
    assert(profiles.ring_offsets[ring] == 5 * ring);
    assert(profiles.ring_offsets[ring + 1] == 5 * (ring + 1));
    const csgrs_vec2_f64_t *points = profiles.points + 5 * ring;
    assert(points[0].x == points[4].x && points[0].y == points[4].y);
    const double lo = (double)ring, hi = 4 - lo;
    unsigned corners = 0;
    for (size_t j = 0; j < 4; ++j) {
      assert((points[j].x == lo || points[j].x == hi) && (points[j].y == lo || points[j].y == hi));
      assert((points[j].x == points[j+1].x) != (points[j].y == points[j+1].y));
      corners |= 1u << ((points[j].x == hi) + 2 * (points[j].y == hi));
    }
    assert(corners == 15);
  }
  csgrs_region_profiles_f64_free(profiles);

  csgrs_curve_region_t *empty = NULL, *recovered = NULL;
  assert(csgrs_curve_region_f64_difference(square, square, &empty) == CSGRS_STATUS_OK);
  csgrs_aabb3_f64_t bounds;
  assert(csgrs_curve_region_f64_bounding_box(empty, &bounds) == CSGRS_STATUS_NO_BOUNDS);
  assert(csgrs_curve_region_f64_revolve(empty, 360, SIZE_MAX, &mesh) == CSGRS_STATUS_RESOURCE_EXHAUSTED);
  assert(mesh == NULL);
  assert(csgrs_curve_region_f64_revolve_solid(empty, 360, SIZE_MAX, &mesh) == CSGRS_STATUS_RESOURCE_EXHAUSTED);
  assert(mesh == NULL);
  assert(csgrs_curve_region_f64_revolve_solid(empty, -270, 3, &mesh) == CSGRS_STATUS_OK);
  assert(mesh != NULL);
  assert(csgrs_triangle_mesh_f64_bounding_box(mesh, &bounds) == CSGRS_STATUS_NO_BOUNDS);
  csgrs_triangle_mesh_free(mesh);
  assert(csgrs_curve_region_f64_union(empty, square, &recovered) == CSGRS_STATUS_OK);
  assert(csgrs_curve_region_f64_bounding_box(recovered, &bounds) == CSGRS_STATUS_OK);
  assert(bounds.mins.x == 0 && bounds.mins.y == 0 && bounds.maxs.x == 2 && bounds.maxs.y == 2);
  assert(csgrs_last_error_message()[0] == '\0');
  csgrs_curve_region_free(recovered);
  csgrs_curve_region_free(empty);
  csgrs_curve_region_free(scaled);
  csgrs_curve_region_free(large);
  csgrs_curve_region_free(opaque);
  csgrs_curve_region_free(composed);
  csgrs_curve_region_free(turned);
  csgrs_curve_region_free(restored);
  csgrs_curve_region_free(rotated);
  csgrs_curve_region_free(square);
  puts("C curve failures preserve categories, diagnostics and output ownership; recovery passed");
}
