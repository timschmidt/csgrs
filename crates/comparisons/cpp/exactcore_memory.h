#ifndef EXACTCORE_HYPER_COMPARISON_MEMORY_H
#define EXACTCORE_HYPER_COMPARISON_MEMORY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ec_memory_fixture ec_memory_fixture;

/* Requested C++ and GMP payload traffic in a serial worker. Zero-byte
 * requests count as one byte. Resizes count the full destination size.
 * Live and peak bytes exclude headers and allocator overhead. The caller
 * must keep cumulative traffic within uint64_t. */
typedef struct ec_memory_stats {
  uint64_t allocation_count;
  uint64_t reallocation_count;
  uint64_t deallocation_count;
  uint64_t allocated_bytes;
  uint64_t reallocated_bytes;
  uint64_t deallocated_bytes;
  uint64_t live_bytes;
  uint64_t peak_live_bytes;
} ec_memory_stats;

enum ec_memory_workload {
  EC_MEMORY_LINE_POINT = 0,
  EC_MEMORY_TRIANGLE_POINT = 1,
  EC_MEMORY_TRIANGLE_PAIR = 2
};

/* Process-wide hooks for the isolated worker. Initialize before GMP use
 * and leave them installed for the process lifetime. Zero means the worker
 * has installed its hooks. It assumes no other owner replaces them. */
int ec_memory_tracking_init(void);

/* Nonzero enables recording. Counted blocks still affect the live total
 * on resize and release while paused. At a quiescent boundary, reset
 * clears traffic and sets peak to current live bytes. Snapshot writes
 * one record to a non-null output and ignores null. */
void ec_memory_tracking_enable(int enabled);
void ec_memory_tracking_reset(void);
void ec_memory_tracking_snapshot(ec_memory_stats *output);

/* Call mpfr_free_cache after fixture teardown, before the final snapshot. */
void ec_memory_release_caches(void);

/* Copy case_count records from the generated scaling corpus. The caller
 * supplies 6, 12 or 18 consecutive int64_t coordinates per case for the
 * selectors above, respectively. Null input is valid only for zero cases.
 * Require distinct line endpoints and proper triangles. Triangle queries
 * must lie in the triangle plane and
 * triangle pairs must have distinct planes to avoid unsafe clipping.
 * Unknown selector, invalid input or construction failure returns null. */
ec_memory_fixture *ec_memory_fixture_new(int workload,
                                        const int64_t *coordinates,
                                        size_t case_count);

/* Run the fixed classification cycle on an exclusively held fixture.
 * A nonzero materialize_outputs retains one int per result until the last
 * query. The caller bounds the checksum (at most three per query).
 * Only success (0) writes the checksum. Null fixture or output, or zero
 * repetitions, returns -1. Output capacity refusal or bad_alloc returns
 * -2. Other caught exceptions, including a wrong classification, return
 * -3. A rejected reservation leaves the fixture available for retry. */
int ec_memory_fixture_run(ec_memory_fixture *fixture, uint64_t repetitions,
                          int materialize_outputs, uint64_t *checksum);

/* Destroy a factory result once. Null is a no-op. */
void ec_memory_fixture_free(ec_memory_fixture *fixture);

#ifdef __cplusplus
}
#endif

#endif
