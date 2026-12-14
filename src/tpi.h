// Copyright 2026 Hannes Janetzek
// SPDX-License-Identifier: ISC

/**
   TPI ("timed parameter input"): timed and ramped parameter values for a
   plugin host, written by other threads or processes.

   One shared memory area per plugin instance holds a header and up to
   TPI_WRITERS lock-free single-writer, single-reader rings of fixed 32-byte
   records. Each writer claims a ring of its own (one writer per ring, always),
   the host's audio thread reads all of them.

   Records say "at time T, set target N to V" (SET), "from T on, go linearly
   to V within DUR" (RAMP) or "N is no longer automated" (RELEASE). T is
   CLOCK_MONOTONIC in microseconds, or a JACK frame time with TPI_FRAMES, or
   "as soon as possible" with TPI_ASAP. The host maps T to a frame of its
   process cycle (tpi_cycle_frame()) and applies the value there.

   Rules:
   - A writer writes its records in time order (ASAP records belong in a ring
     of their own: a reader stops at the first record of a ring that is due
     later than the current cycle, so an ASAP record behind a future one waits
     for it). A record due before the previous one of its ring is applied when
     read and counted as late.
   - A full ring drops the records that don't fit and counts them (dropped);
     the writer recovers with a SET.
   - Values are effective values in the target's own units: the host adds
     nothing. A host prints no value echo (jalv: #CTR>) for automated targets.
   - Targets are the host's control indices (jalv: the N of "set N").

   Header-only C11. Both sides include this file; the layout is version 1.
*/

#ifndef TPI_H
#define TPI_H

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TPI_MAGIC 0x31495054u ///< "TPI1", little-endian
#define TPI_VERSION 1u
#define TPI_WRITERS 4u
#define TPI_DEFAULT_CAPACITY 1024u ///< Records per ring (32 KiB)
#define TPI_ALIGN 64u              ///< Cache line: rings and records start on one

/// Ring slots by convention (any writer may claim any free slot)
enum tpi_slot {
  TPI_SLOT_HOST      = 0, ///< The host application's timed writer (zynthian's modulation tick)
  TPI_SLOT_RENDERER  = 1, ///< A native renderer (frame-stamped)
  TPI_SLOT_HOST_ASAP = 2, ///< The host application's untimed (TPI_ASAP) writer
  TPI_SLOT_CLI       = 3  ///< The plugin host's own command line (jalv: at/ramp/release)
};

enum tpi_kind {
  TPI_SET     = 1, ///< value at t
  TPI_RAMP    = 2, ///< from the current value at t to value at t + dur_us
  TPI_RELEASE = 3, ///< the target is no longer automated (keeps its value)
  TPI_MOD     = 4  ///< reserved: an offset around a base (CLAP-style)
};

enum tpi_flags {
  TPI_ASAP   = 1, ///< ignore the time: the first cycle that reads it, frame 0
  TPI_FRAMES = 2, ///< t_frames is valid (a JACK frame time), not t_us
  TPI_LOG    = 4  ///< RAMP: geometric interpolation (logarithmic targets)
};

/// One record (32 bytes)
typedef struct {
  uint64_t t_us;     ///< CLOCK_MONOTONIC us when due (RAMP: when it starts)
  uint32_t t_frames; ///< JACK frame time, with TPI_FRAMES (wraps like jack_nframes_t)
  uint16_t kind;     ///< enum tpi_kind
  uint16_t flags;    ///< enum tpi_flags
  uint32_t target;   ///< Control index in the host
  float    value;    ///< SET: the value; RAMP: the value reached at t + dur_us
  uint32_t dur_us;   ///< RAMP duration (0: like a SET)
  uint32_t tag;      ///< The writer's own number (e.g. a sequence), not used by the host
} tpi_event;

/// One ring: one writer, one reader (64 bytes)
typedef struct {
  _Atomic uint32_t claimed;   ///< Writer's id (pid), 0: free (claim with CAS)
  _Atomic uint32_t write_idx; ///< Records written (wraps), written by the writer
  _Atomic uint32_t read_idx;  ///< Records read (wraps), written by the reader
  _Atomic uint32_t dropped;   ///< Records the writer couldn't write (ring full)
  _Atomic uint32_t late;      ///< Records read after their time (reader)
  _Atomic uint32_t applied;   ///< Records read and applied (reader)
  uint32_t         capacity;  ///< Records, a power of 2
  uint32_t         offset;    ///< Of the first record, from the start of the area
  uint8_t          reserved[TPI_ALIGN - 32];
} tpi_ring;

/// The shared memory area's header (64 bytes, then the rings)
typedef struct {
  uint32_t         magic;        ///< TPI_MAGIC
  uint32_t         version;      ///< TPI_VERSION
  uint32_t         header_size;  ///< sizeof(tpi_header)
  uint32_t         record_size;  ///< sizeof(tpi_event)
  uint32_t         total_size;   ///< Of the area, bytes
  _Atomic uint32_t n_targets;    ///< Set by the reader when it attaches (0: no reader yet)
  _Atomic uint32_t reader_alive; ///< Incremented by the reader every cycle (a watchdog)
  _Atomic uint32_t reader_pid;   ///< The reader's process id, once attached
  uint8_t          reserved[TPI_ALIGN - 32];
  tpi_ring         rings[TPI_WRITERS];
} tpi_header;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(tpi_event) == 32, "tpi_event must be 32 bytes");
_Static_assert(sizeof(tpi_ring) == TPI_ALIGN, "tpi_ring must be one cache line");
_Static_assert(sizeof(tpi_header) == TPI_ALIGN * (1 + TPI_WRITERS), "tpi_header layout");
#endif

/// Bytes of an area with rings of capacity records each
static inline size_t
tpi_area_size(uint32_t capacity)
{
  return sizeof(tpi_header) + (size_t)TPI_WRITERS * capacity * sizeof(tpi_event);
}

/**
   Initialise an area (the creator, before handing it to reader and writers).

   @param mem The area, at least tpi_area_size(capacity) bytes, zeroed.
   @param size Its size in bytes.
   @param capacity Records per ring, a power of 2.
   @return 0, or -1 if the size or capacity is wrong.
*/
static inline int
tpi_init(void* mem, size_t size, uint32_t capacity)
{
  if (!mem || !capacity || (capacity & (capacity - 1u)) ||
      size < tpi_area_size(capacity) || size > UINT32_MAX) {
    return -1;
  }

  tpi_header* const hdr = (tpi_header*)mem;
  memset(hdr, 0, sizeof(*hdr));
  hdr->magic       = TPI_MAGIC;
  hdr->version     = TPI_VERSION;
  hdr->header_size = (uint32_t)sizeof(tpi_header);
  hdr->record_size = (uint32_t)sizeof(tpi_event);
  hdr->total_size  = (uint32_t)size;
  for (uint32_t i = 0u; i < TPI_WRITERS; ++i) {
    hdr->rings[i].capacity = capacity;
    hdr->rings[i].offset =
      (uint32_t)(sizeof(tpi_header) + (size_t)i * capacity * sizeof(tpi_event));
  }
  return 0;
}

/**
   Check an area someone else initialised (magic, version, sizes, rings).

   A reader keeps the capacities and offsets it checked (tpi_ring_view), it
   doesn't read them again from memory others can write.

   @return The header, or NULL if the area isn't a valid TPI area.
*/
static inline tpi_header*
tpi_check(void* mem, size_t size)
{
  tpi_header* const hdr = (tpi_header*)mem;
  if (!mem || size < sizeof(tpi_header) || hdr->magic != TPI_MAGIC ||
      hdr->version != TPI_VERSION || hdr->header_size != sizeof(tpi_header) ||
      hdr->record_size != sizeof(tpi_event) || hdr->total_size > size) {
    return NULL;
  }
  for (uint32_t i = 0u; i < TPI_WRITERS; ++i) {
    const uint32_t cap = hdr->rings[i].capacity;
    const uint64_t end =
      (uint64_t)hdr->rings[i].offset + (uint64_t)cap * sizeof(tpi_event);
    if (!cap || (cap & (cap - 1u)) || hdr->rings[i].offset % 8u ||
        hdr->rings[i].offset < sizeof(tpi_header) || end > hdr->total_size) {
      return NULL;
    }
  }
  return hdr;
}

/// A ring as a reader or writer checked it: pointers it doesn't re-read
typedef struct {
  tpi_ring*  ring;
  tpi_event* records;
  uint32_t   mask; ///< capacity - 1
} tpi_ring_view;

static inline tpi_ring_view
tpi_view(tpi_header* hdr, uint32_t slot)
{
  tpi_ring_view v = {NULL, NULL, 0u};
  if (hdr && slot < TPI_WRITERS) {
    v.ring    = &hdr->rings[slot];
    v.records = (tpi_event*)((uint8_t*)hdr + hdr->rings[slot].offset);
    v.mask    = hdr->rings[slot].capacity - 1u;
  }
  return v;
}

//-----------------------------------------------------------------------------
// Writer side
//-----------------------------------------------------------------------------

/**
   Claim a ring for a writer.

   @param id The writer's id, not 0 (its pid).
   @return 0 if the ring is now (or was already) id's, -1 if another writer
   has it.
*/
static inline int
tpi_claim(tpi_header* hdr, uint32_t slot, uint32_t id)
{
  if (!hdr || slot >= TPI_WRITERS || !id) {
    return -1;
  }
  uint32_t expected = 0u;
  if (atomic_compare_exchange_strong(&hdr->rings[slot].claimed, &expected, id)) {
    return 0;
  }
  return expected == id ? 0 : -1;
}

/// Give up a ring claimed with tpi_claim() (its unread records stay)
static inline void
tpi_unclaim(tpi_header* hdr, uint32_t slot, uint32_t id)
{
  if (hdr && slot < TPI_WRITERS) {
    uint32_t expected = id;
    atomic_compare_exchange_strong(&hdr->rings[slot].claimed, &expected, 0u);
  }
}

/**
   Write records to a ring (its one writer only).

   Writes as many as fit, in order, and makes them visible to the reader at
   once. Those that don't fit are dropped and counted in the ring's dropped.

   @return The number of records written.
*/
static inline uint32_t
tpi_write(tpi_ring_view v, const tpi_event* events, uint32_t n)
{
  if (!v.ring || !n) {
    return 0u;
  }
  const uint32_t w    = atomic_load_explicit(&v.ring->write_idx, memory_order_relaxed);
  const uint32_t r    = atomic_load_explicit(&v.ring->read_idx, memory_order_acquire);
  const uint32_t room = (v.mask + 1u) - (w - r);
  const uint32_t k    = n < room ? n : room;
  for (uint32_t i = 0u; i < k; ++i) {
    v.records[(w + i) & v.mask] = events[i];
  }
  if (k) {
    atomic_store_explicit(&v.ring->write_idx, w + k, memory_order_release);
  }
  if (k < n) {
    atomic_fetch_add_explicit(&v.ring->dropped, n - k, memory_order_relaxed);
  }
  return k;
}

//-----------------------------------------------------------------------------
// Reader side
//-----------------------------------------------------------------------------

/// The oldest unread record of a ring, or NULL (its one reader only)
static inline const tpi_event*
tpi_peek(tpi_ring_view v)
{
  if (!v.ring) {
    return NULL;
  }
  const uint32_t r = atomic_load_explicit(&v.ring->read_idx, memory_order_relaxed);
  const uint32_t w = atomic_load_explicit(&v.ring->write_idx, memory_order_acquire);
  if (w == r || w - r > v.mask + 1u) {
    // Empty, or a write index no writer could have written: nothing to read
    return NULL;
  }
  return &v.records[r & v.mask];
}

/// Mark the record tpi_peek() returned as read
static inline void
tpi_pop(tpi_ring_view v)
{
  const uint32_t r = atomic_load_explicit(&v.ring->read_idx, memory_order_relaxed);
  atomic_store_explicit(&v.ring->read_idx, r + 1u, memory_order_release);
}

/// Unread records of a ring (the reader: how many it may read; a writer: how many are pending)
static inline uint32_t
tpi_pending(tpi_ring_view v)
{
  if (!v.ring) {
    return 0u;
  }
  const uint32_t r = atomic_load_explicit(&v.ring->read_idx, memory_order_acquire);
  const uint32_t w = atomic_load_explicit(&v.ring->write_idx, memory_order_acquire);
  return w - r;
}

//-----------------------------------------------------------------------------
// Time: CLOCK_MONOTONIC us to frames
//-----------------------------------------------------------------------------

/**
   A process cycle, for mapping records' times to its frames.

   With JACK: f0 and the cycle start t0_jack from jack_get_cycle_times(), and
   the offset between CLOCK_MONOTONIC and JACK's clock measured in the same
   cycle (mono_now - jack_get_time()): JACK's clock is CLOCK_MONOTONIC with
   pipewire-jack but CLOCK_MONOTONIC_RAW with jackd2, which differ by what NTP
   slewed since boot. Never give CLOCK_MONOTONIC times to jack_time_to_frames().
*/
typedef struct {
  uint32_t f0;    ///< Frame time of the cycle's first frame
  uint32_t n;     ///< Frames in the cycle
  int64_t  t0_us; ///< CLOCK_MONOTONIC us of the cycle's first frame
  double   rate;  ///< Sample rate
} tpi_cycle;

/// The CLOCK_MONOTONIC time of a JACK time t_jack, with mono_now and jack_now read together
static inline int64_t
tpi_jack_to_mono(uint64_t t_jack_us, int64_t mono_now_us, uint64_t jack_now_us)
{
  return (int64_t)t_jack_us + (mono_now_us - (int64_t)jack_now_us);
}

/**
   The frame of a cycle a record is due at, relative to its first frame.

   Negative: due before the cycle (late, or ASAP: 0); >= cycle->n: due in a
   later cycle. Frame times wrap (32 bits): the difference is wrap-safe within
   2^31 frames (12 hours at 48 kHz).
*/
static inline int64_t
tpi_cycle_frame(const tpi_event* ev, const tpi_cycle* cycle)
{
  if (ev->flags & TPI_ASAP) {
    return 0;
  }
  if (ev->flags & TPI_FRAMES) {
    return (int32_t)(ev->t_frames - cycle->f0);
  }
  const double dt = (double)((int64_t)ev->t_us - cycle->t0_us);
  const double f  = dt * cycle->rate / 1e6;
  // Round to the nearest frame, and keep far-off times in range
  if (f > 4e18 || f < -4e18) {
    return f > 0 ? INT64_MAX / 2 : INT64_MIN / 2;
  }
  return (int64_t)(f < 0 ? f - 0.5 : f + 0.5);
}

/**
   The ring whose oldest record is due first in a cycle, merging the rings
   by time (ties: the lower slot).

   @param frame Set to that record's frame (tpi_cycle_frame()).
   @return The index in views of the ring, or -1 if no ring has a record due
   before the end of the cycle.
*/
static inline int
tpi_next_due(const tpi_ring_view* views,
             uint32_t             n_views,
             const tpi_cycle*     cycle,
             int64_t*             frame)
{
  int     best       = -1;
  int64_t best_frame = 0;
  for (uint32_t i = 0u; i < n_views; ++i) {
    const tpi_event* const ev = tpi_peek(views[i]);
    if (ev) {
      const int64_t f = tpi_cycle_frame(ev, cycle);
      if (f < (int64_t)cycle->n && (best < 0 || f < best_frame)) {
        best       = (int)i;
        best_frame = f;
      }
    }
  }
  *frame = best_frame;
  return best;
}

/**
   The value of a ramp from v0 to v1 at progress p (0..1, clamped).

   Geometric with log (both values of one sign, not 0), else linear.
*/
static inline float
tpi_ramp_value(float v0, float v1, double p, int log)
{
  if (p <= 0.0) {
    return v0;
  }
  if (p >= 1.0) {
    return v1;
  }
  if (log && ((v0 > 0.0f && v1 > 0.0f) || (v0 < 0.0f && v1 < 0.0f))) {
    // v0 * (v1 / v0) ^ p
    return (float)((double)v0 * pow((double)v1 / (double)v0, p));
  }
  return (float)((double)v0 + ((double)v1 - (double)v0) * p);
}

#ifdef __cplusplus
}
#endif

#endif // TPI_H
