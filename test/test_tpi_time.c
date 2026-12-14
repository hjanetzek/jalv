// Copyright 2026 Hannes Janetzek
// SPDX-License-Identifier: ISC

// The TPI time mapping (src/tpi.h): CLOCK_MONOTONIC us to cycle frames with
// synthetic cycle times, JACK clocks that are CLOCK_MONOTONIC (pipewire-jack,
// offset 0) or CLOCK_MONOTONIC_RAW (jackd2, here -191 s), frame times that wrap
// at 2^32, late, future and ASAP records, and ramp values.

#undef NDEBUG

#include "tpi.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static tpi_event
ev_us(uint64_t t_us)
{
  tpi_event ev = {t_us, 0u, TPI_SET, 0u, 0u, 0.0f, 0u, 0u};
  return ev;
}

static tpi_event
ev_frames(uint32_t frames)
{
  tpi_event ev = {0u, frames, TPI_SET, TPI_FRAMES, 0u, 0.0f, 0u, 0u};
  return ev;
}

/// A cycle as jalv builds it from JACK's cycle times and a clock offset
static tpi_cycle
cycle_from_jack(uint32_t f0,
                uint64_t t0_jack,
                int64_t  mono_now,
                uint64_t jack_now,
                uint32_t n,
                double   rate)
{
  tpi_cycle c = {f0, n, tpi_jack_to_mono(t0_jack, mono_now, jack_now), rate};
  return c;
}

static void
test_offsets(void)
{
  // The same instant (cycle start at MONOTONIC 500.000000 s, read 3 ms into the cycle)
  // seen through JACK clocks offset by 0 (pipewire-jack) and -191.5 s (jackd2's RAW)
  const int64_t mono_start = 500000000;
  const int64_t offsets[]  = {0, -191500000, 191500000, 7};
  for (unsigned i = 0; i < 4; ++i) {
    const int64_t   off = offsets[i];
    const tpi_cycle c   = cycle_from_jack(48000u,
                                        (uint64_t)(mono_start + off),
                                        mono_start + 3000,
                                        (uint64_t)(mono_start + 3000 + off),
                                        256u,
                                        48000.0);
    assert(c.t0_us == mono_start);

    // A record at the cycle start is frame 0; 1 ms later frame 48
    tpi_event ev = ev_us((uint64_t)mono_start);
    assert(tpi_cycle_frame(&ev, &c) == 0);
    ev = ev_us((uint64_t)mono_start + 1000u);
    assert(tpi_cycle_frame(&ev, &c) == 48);
    // Rounded to the nearest frame: 1010 us = 48.48 frames, 1011 us = 48.53
    ev = ev_us((uint64_t)mono_start + 1010u);
    assert(tpi_cycle_frame(&ev, &c) == 48);
    ev = ev_us((uint64_t)mono_start + 1011u);
    assert(tpi_cycle_frame(&ev, &c) == 49);
    // Late: before the cycle
    ev = ev_us((uint64_t)mono_start - 1000u);
    assert(tpi_cycle_frame(&ev, &c) == -48);
    ev = ev_us((uint64_t)mono_start - 1010u);
    assert(tpi_cycle_frame(&ev, &c) == -48);
    // Future: in a later cycle (5.333 ms = 256 frames is the next cycle's first)
    ev = ev_us((uint64_t)mono_start + 5334u);
    assert(tpi_cycle_frame(&ev, &c) == 256);
    // Far off in either direction stays in range
    ev = ev_us(UINT64_MAX / 2);
    assert(tpi_cycle_frame(&ev, &c) > 256);
    ev = ev_us(0);
    assert(tpi_cycle_frame(&ev, &c) < 0);
  }

  // The JACK clock wrongly taken for MONOTONIC (jackd2 without the offset) would put a
  // record 191.5 s off: the offset matters
  const tpi_cycle c = cycle_from_jack(0u, 1000000000u, 1000000000, 1000000000u, 256u, 48000.0);
  tpi_event       ev = ev_us(1000000000u - 191500000u);
  assert(tpi_cycle_frame(&ev, &c) == -(int64_t)191500 * 48);
}

static void
test_frames(void)
{
  // Frame-stamped records, also across the 2^32 wrap
  const uint32_t f0s[] = {0u, 1000u, UINT32_MAX - 100u, UINT32_MAX};
  for (unsigned i = 0; i < 4; ++i) {
    const tpi_cycle c  = {f0s[i], 128u, 0, 48000.0};
    tpi_event       ev = ev_frames(f0s[i]);
    assert(tpi_cycle_frame(&ev, &c) == 0);
    ev = ev_frames(f0s[i] + 127u);
    assert(tpi_cycle_frame(&ev, &c) == 127);
    ev = ev_frames(f0s[i] + 200u); // wraps for the last two
    assert(tpi_cycle_frame(&ev, &c) == 200);
    ev = ev_frames(f0s[i] - 5u);
    assert(tpi_cycle_frame(&ev, &c) == -5);
  }
}

static void
test_asap(void)
{
  const tpi_cycle c  = {1000u, 64u, 1000000, 44100.0};
  tpi_event       ev = ev_us(99999999u);
  ev.flags           = TPI_ASAP;
  assert(tpi_cycle_frame(&ev, &c) == 0);
  ev.t_us = 0u;
  assert(tpi_cycle_frame(&ev, &c) == 0);
}

static void
test_rates(void)
{
  // 44.1 kHz and 96 kHz: 10 ms = 441 / 960 frames
  const tpi_cycle c441 = {0u, 512u, 0, 44100.0};
  const tpi_cycle c96  = {0u, 1024u, 0, 96000.0};
  tpi_event       ev   = ev_us(10000u);
  assert(tpi_cycle_frame(&ev, &c441) == 441);
  assert(tpi_cycle_frame(&ev, &c96) == 960);
}

static void
test_ramp_values(void)
{
  assert(tpi_ramp_value(0.0f, 1.0f, -0.5, 0) == 0.0f);
  assert(tpi_ramp_value(0.0f, 1.0f, 0.25, 0) == 0.25f);
  assert(tpi_ramp_value(0.0f, 1.0f, 2.0, 0) == 1.0f);
  assert(tpi_ramp_value(4.0f, -4.0f, 0.5, 0) == 0.0f);
  // Geometric: halfway from 100 to 10000 is 1000
  assert(fabsf(tpi_ramp_value(100.0f, 10000.0f, 0.5, 1) - 1000.0f) < 0.01f);
  assert(fabsf(tpi_ramp_value(-2.0f, -8.0f, 0.5, 1) + 4.0f) < 1e-5f);
  // Across 0 or from 0 a log ramp is linear
  assert(tpi_ramp_value(0.0f, 10.0f, 0.5, 1) == 5.0f);
  assert(tpi_ramp_value(-1.0f, 1.0f, 0.5, 1) == 0.0f);
}

int
main(void)
{
  test_offsets();
  test_frames();
  test_asap();
  test_rates();
  test_ramp_values();
  printf("test_tpi_time: ok\n");
  return 0;
}
