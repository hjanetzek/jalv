// Copyright 2026 Hannes Janetzek
// SPDX-License-Identifier: ISC

// The TPI rings (src/tpi.h): layout checks, claim, wrap, overflow, a writer and
// a reader thread, and the merge of several rings by time.

#undef NDEBUG

#include "tpi.h"

#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void*
new_area(uint32_t capacity, size_t* size)
{
  *size     = tpi_area_size(capacity);
  void* mem = NULL;
  assert(!posix_memalign(&mem, TPI_ALIGN, *size));
  memset(mem, 0, *size);
  assert(!tpi_init(mem, *size, capacity));
  return mem;
}

static tpi_event
ev_at(uint64_t t_us, uint32_t target, float value)
{
  tpi_event ev = {t_us, 0u, TPI_SET, 0u, target, value, 0u, 0u};
  return ev;
}

static void
test_layout(void)
{
  assert(sizeof(tpi_event) == 32);
  assert(sizeof(tpi_ring) == 64);
  assert(sizeof(tpi_header) == 64 * 5);
  assert(offsetof(tpi_header, rings) == 64);
  assert(tpi_area_size(1024) == 320 + 4 * 1024 * 32);

  size_t size = 0;
  void*  mem  = new_area(16, &size);
  assert(tpi_check(mem, size) == mem);

  // Wrong sizes and capacities are refused
  char small[64] = {0};
  assert(tpi_init(small, sizeof(small), 16) < 0);
  assert(tpi_init(mem, size, 12) < 0);
  assert(!tpi_check(mem, size - 1) || ((tpi_header*)mem)->total_size <= size - 1);
  assert(!tpi_check(mem, 10));

  // A corrupt header is refused
  tpi_header* const hdr = (tpi_header*)mem;
  hdr->rings[2].offset  = (uint32_t)size; // past the end
  assert(!tpi_check(mem, size));
  hdr->rings[2].offset = 320 + 2 * 16 * 32;
  assert(tpi_check(mem, size));
  hdr->rings[1].capacity = 7; // not a power of 2
  assert(!tpi_check(mem, size));
  hdr->rings[1].capacity = 16;
  hdr->version           = 2;
  assert(!tpi_check(mem, size));
  free(mem);
}

static void
test_claim(void)
{
  size_t            size = 0;
  tpi_header* const hdr  = (tpi_header*)new_area(16, &size);
  assert(!tpi_claim(hdr, 0, 100));
  assert(!tpi_claim(hdr, 0, 100)); // its own again
  assert(tpi_claim(hdr, 0, 200) < 0);
  assert(tpi_claim(hdr, 4, 200) < 0); // no such slot
  assert(tpi_claim(hdr, 1, 0) < 0);   // id 0 means free
  tpi_unclaim(hdr, 0, 200);           // not its: stays
  assert(tpi_claim(hdr, 0, 200) < 0);
  tpi_unclaim(hdr, 0, 100);
  assert(!tpi_claim(hdr, 0, 200));
  free(hdr);
}

static void
test_wrap_and_overflow(void)
{
  size_t              size = 0;
  tpi_header* const   hdr  = (tpi_header*)new_area(8, &size);
  const tpi_ring_view v    = tpi_view(hdr, 0);

  // Push the indices near the 32-bit wrap first
  atomic_store(&v.ring->write_idx, UINT32_MAX - 3u);
  atomic_store(&v.ring->read_idx, UINT32_MAX - 3u);

  uint32_t next_in  = 0;
  uint32_t next_out = 0;
  for (int round = 0; round < 50; ++round) {
    tpi_event evs[5];
    for (int i = 0; i < 5; ++i) {
      evs[i] = ev_at(next_in + (uint32_t)i, 1, (float)(next_in + (uint32_t)i));
    }
    assert(tpi_write(v, evs, 5) == 5);
    next_in += 5;
    assert(tpi_pending(v) == next_in - next_out);
    while (next_out + 2 < next_in) {
      const tpi_event* ev = tpi_peek(v);
      assert(ev && ev->t_us == next_out);
      tpi_pop(v);
      ++next_out;
    }
  }
  while (tpi_peek(v)) {
    assert(tpi_peek(v)->t_us == next_out);
    tpi_pop(v);
    ++next_out;
  }
  assert(next_out == next_in);

  // Overflow: 8 fit, the rest are dropped and counted
  tpi_event evs[12];
  for (int i = 0; i < 12; ++i) {
    evs[i] = ev_at((uint64_t)i, 2, 0.0f);
  }
  assert(atomic_load(&v.ring->dropped) == 0);
  assert(tpi_write(v, evs, 12) == 8);
  assert(atomic_load(&v.ring->dropped) == 4);
  assert(tpi_write(v, evs, 1) == 0);
  assert(atomic_load(&v.ring->dropped) == 5);
  for (uint64_t i = 0; i < 8; ++i) {
    assert(tpi_peek(v)->t_us == i);
    tpi_pop(v);
  }
  assert(!tpi_peek(v));

  // A write index no writer could have written reads as empty
  atomic_store(&v.ring->write_idx, atomic_load(&v.ring->read_idx) + 1000u);
  assert(!tpi_peek(v));
  free(hdr);
}

#define N_THREAD_EVENTS 2000000u

typedef struct {
  tpi_ring_view v;
} ThreadArg;

static void*
writer_thread(void* arg)
{
  const tpi_ring_view v = ((ThreadArg*)arg)->v;
  uint32_t            i = 0;
  while (i < N_THREAD_EVENTS) {
    tpi_event evs[3];
    uint32_t  n = 0;
    for (; n < 3 && i + n < N_THREAD_EVENTS; ++n) {
      evs[n] = ev_at(i + n, i + n, (float)(i + n) * 0.5f);
      evs[n].tag = ~(i + n);
    }
    // Writes what fits; the rest again later (no drops wanted here: retry)
    const uint32_t room = (v.mask + 1u) - tpi_pending(v);
    if (room < n) {
      continue;
    }
    assert(tpi_write(v, evs, n) == n);
    i += n;
  }
  return NULL;
}

static void
test_threads(void)
{
  size_t            size = 0;
  tpi_header* const hdr  = (tpi_header*)new_area(64, &size);
  ThreadArg         arg  = {tpi_view(hdr, 1)};
  pthread_t         thread;
  assert(!pthread_create(&thread, NULL, writer_thread, &arg));

  uint32_t expected = 0;
  while (expected < N_THREAD_EVENTS) {
    const tpi_event* ev = tpi_peek(arg.v);
    if (!ev) {
      continue;
    }
    // Every field as written: the reader never sees a record before it is complete
    assert(ev->t_us == expected);
    assert(ev->target == expected);
    assert(ev->value == (float)expected * 0.5f);
    assert(ev->tag == ~expected);
    tpi_pop(arg.v);
    ++expected;
  }
  pthread_join(thread, NULL);
  assert(!tpi_peek(arg.v));
  assert(atomic_load(&arg.v.ring->dropped) == 0);
  free(hdr);
}

static void
test_merge(void)
{
  size_t            size = 0;
  tpi_header* const hdr  = (tpi_header*)new_area(16, &size);
  tpi_ring_view     views[TPI_WRITERS];
  for (uint32_t i = 0; i < TPI_WRITERS; ++i) {
    views[i] = tpi_view(hdr, i);
  }

  // 48 kHz, 256 frames from t0 = 1 s: 1000 us = 48 frames
  const tpi_cycle cycle = {1000u, 256u, 1000000, 48000.0};

  // Ring 0: 1000, 1003000 (due later); ring 1: 1001000, 1002000;
  // ring 2: ASAP; ring 3: late (t = 999000), frame-stamped at f0 + 100
  tpi_event r0[] = {ev_at(1000000, 0, 0), ev_at(1003000, 0, 3)};
  tpi_event r1[] = {ev_at(1001000, 1, 1), ev_at(1002000, 1, 2)};
  tpi_event r2[] = {ev_at(5000000, 2, 9)};
  r2[0].flags    = TPI_ASAP;
  tpi_event r3[] = {ev_at(999000, 3, -1), ev_at(0, 3, 7)};
  r3[1].flags    = TPI_FRAMES;
  r3[1].t_frames = 1100u;
  tpi_write(views[0], r0, 2);
  tpi_write(views[1], r1, 2);
  tpi_write(views[2], r2, 1);
  tpi_write(views[3], r3, 2);

  // Expected order and frames: the late one (-48), ring 0's (0) before the ASAP one
  // (0, higher slot), then 48, 96, 100, and 1003000 (144) last
  const int     slots[]  = {3, 0, 2, 1, 1, 3, 0};
  const int64_t frames[] = {-48, 0, 0, 48, 96, 100, 144};
  for (unsigned i = 0; i < 7; ++i) {
    int64_t   frame = 0;
    const int slot  = tpi_next_due(views, TPI_WRITERS, &cycle, &frame);
    assert(slot == slots[i]);
    assert(frame == frames[i]);
    tpi_pop(views[slot]);
  }
  int64_t frame = 0;
  assert(tpi_next_due(views, TPI_WRITERS, &cycle, &frame) < 0);

  // A record due after the cycle stays in its ring
  tpi_event later[] = {ev_at(1000000 + 6000, 0, 0)}; // frame 288 >= 256
  tpi_write(views[0], later, 1);
  assert(tpi_next_due(views, TPI_WRITERS, &cycle, &frame) < 0);
  assert(tpi_pending(views[0]) == 1);
  free(hdr);
}

int
main(void)
{
  test_layout();
  test_claim();
  test_wrap_and_overflow();
  test_threads();
  test_merge();
  printf("test_tpi_ring: ok\n");
  return 0;
}
